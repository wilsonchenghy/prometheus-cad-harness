"""
The CAD harness in a browser: ``python -m cad_bench.studio_view prog.py out/`` opens a local page showing the design
live - the 3D model part by part (orbit, hide / isolate / explode, section, measure), the run's stage, every check
finding (click one: its parts light up), the renders and drawings, the design's parameters as sliders, the version
history - and takes feedback by DRAWING on the model: circle, scribble, arrow, box or pin a note on a part, type or
dictate the suggestion, submit. The agent designing (Claude Code running the harness) picks the feedback up with
``python -m cad_bench.studio_view next out/`` (it blocks with --wait), edits the program, and the page shows the
rebuilt design seconds later.

    python -m cad_bench.studio_view prog.py out/ [--port 8765] [--no-open] [--full] [--no-watch] [--no-renders]
    python -m cad_bench.studio_view next out/ [--wait 540] [--peek]      # the next feedback bundle (JSON); marks it taken
    python -m cad_bench.studio_view done out/ fb_0003 "what I changed"   # resolved: the page shows it
    python -m cad_bench.studio_view say out/ "text" [--parts a,b] [--at x,y,z]   # a line to the person at the page
    (The page's Chat tab goes to the terminal session while one waits on ``next --wait``: a chat message is a bundle
    with "chat": true; ``say`` lines and ``done``'s note are the reply. With no one listening it runs ``claude -p``.)
    python -m cad_bench.studio_view wait out/ [--timeout 540]            # the verdict of the build of the program as it is
    python -m cad_bench.studio_view status out/
    python -m cad_bench.agent_build prog.py out/ --view                  # agent_build's round, shown in the viewer

A build is a VERSION (out/versions/v0007/): the program's code as built, its geometry, its check summary (the same
JSON agent_build prints), its renders. Each build streams: GEOMETRY first (a warm worker runs the program and writes a
GLB per part: about a second plus the program's own time; the page swaps it in without moving the camera), then the
CHECKS (agent_build's quick tier, or --full) and the RENDERS in parallel. A newer build (a saved edit, a slider, a
restore) stops the one running. With --watch (the default) the viewer rebuilds whenever the program file changes, so
the agent's loop is: next -> edit prog.py -> wait (the verdict) -> done.

Files (all under out/):
  versions/vNNNN/        program.py, meta.json, geom.json + <part>.glb, summary.json, render.png, views*.png, checks/
  view/events.jsonl      the event stream the page plays (one JSON per line: build, stage, geometry, checks, renders,
                         feedback, feedback_taken, feedback_done, say)
  view/state.json        the program, the current version
  feedback/fb_NNNN/      bundle.json (text, the instruction in words, camera, marks: the parts and 3D points circled,
                         pins), marked.png (the view with the markup), clean.png (the same view without)
  viewer.json            the running viewer's address and pid (agent_build --view reuses it)

Python's standard library only for the server (http.server); three.js r160 (MIT) ships in studio_view_assets/vendor.
The server listens on 127.0.0.1 only and every POST carries a per-run token the page was served with.
"""
from __future__ import annotations

import fnmatch
import hashlib
import json
import math
import os
import re
import secrets
import shutil
import signal
import subprocess
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional

HERE = Path(__file__).resolve().parent
BACKEND = HERE.parent
ASSETS = HERE / "studio_view_assets"
if str(BACKEND) not in sys.path:
    sys.path.insert(0, str(BACKEND))

CTYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".png": "image/png",
          ".jpg": "image/jpeg", ".svg": "image/svg+xml", ".json": "application/json", ".glb": "model/gltf-binary",
          ".pdf": "application/pdf", ".gif": "image/gif", ".mp4": "video/mp4", ".step": "application/step",
          ".stl": "model/stl", ".txt": "text/plain; charset=utf-8", ".py": "text/plain; charset=utf-8"}
REVIEW_IMAGES = ("render.png", "views_color.png", "views.png", "exploded.png", "closeups.png", "drawing.png",
                 "schematic.png", "look.png")


def _now() -> float:
    return round(time.time(), 3)


def _disk_free_mb(path) -> Optional[float]:
    try:
        import shutil
        return shutil.disk_usage(str(path)).free / 1024 ** 2
    except OSError:
        return None


DISK_FULL_HELP = ("Free some space (old out/ folders, ~/.cache/prometheus: `python -m occ_services.incr_cache clear`) "
                  "and press Rebuild.")


# ------------------------------------------------------------------------------------------------------- disk tidy
CACHE_HOME = Path.home() / ".cache" / "prometheus"
TIDY_KEEP = ("parts/datasheets", "parts/kicad", "freerouting", "warm")   # (downloaded libraries, not results: kept)
FINISHED = ("done", "error", "superseded")


def _pid_alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
        return True
    except (OSError, TypeError, ValueError):
        return False


def _du(path: Path) -> int:
    if path.is_file():
        return path.stat().st_size
    seen, total = set(), 0
    for f in path.rglob("*"):                           # (a design snapshot hard-linked into versions counts once)
        if f.is_file():
            st = f.stat()
            if st.st_ino not in seen:
                seen.add(st.st_ino)
                total += st.st_size
    return total


def _drop_unlinked_designs(out: Path) -> int:
    """out/designs: the SolidCraft design snapshots no version links any more (their versions were removed). The
    bytes freed."""
    freed = 0
    for f in (out / "designs").glob("*") if (out / "designs").is_dir() else []:
        try:
            st = f.stat()
            if f.is_file() and st.st_nlink <= 1 and not f.name.startswith("."):
                f.unlink()
                freed += st.st_size
        except OSError:
            pass
    return freed


def _shed(vdir: Path) -> int:
    """a finished version keeps what the viewer shows: the check meshes and model.stl go (a re-render remakes it),
    the STEP files are gzipped (the downloads still work: /files/ serves the .gz). The bytes freed"""
    import gzip
    before = _du(vdir)
    ck = vdir / "checks"
    for f in list(ck.glob("*.glb")) + list(ck.glob("*.stl")) + [vdir / "model.stl"]:
        f.unlink(missing_ok=True)
    for f in ck.glob("*.step"):
        gz = f.with_name(f.name + ".gz")
        with open(f, "rb") as a, gzip.open(gz, "wb", compresslevel=6) as b:
            shutil.copyfileobj(a, b)
        f.unlink()
    return before - _du(vdir)


def tidy(cap_mb: Optional[float] = None, days: Optional[float] = None, keep: Optional[int] = None,
         home: Optional[Path] = None, cache: Optional[Path] = None) -> dict:
    """the disk the viewer uses kept small. Nothing runs while the app is closed, so this runs when a viewer or the
    gallery starts and after each build (STUDIO_CACHE_MB=500, STUDIO_CACHE_DAYS=30, STUDIO_KEEP_VERSIONS=3):
    1. every finished version of a gallery copy sheds its check scratch (_shed)
    2. a copy with no viewer open keeps its newest KEEP versions
    3. results not touched in DAYS go, then the oldest until the total is under the cap: cache files, old versions,
       whole copies. Never: a copy with its viewer open (only step 1), the newest version of a copy, a copy whose
       program was edited (its program and newest version stay), the downloaded libraries (TIDY_KEEP), anything
       touched in the last hour (a build may be using it)"""
    cap = float(cap_mb if cap_mb is not None else os.getenv("STUDIO_CACHE_MB", "500")) * 1024 ** 2
    age = float(days if days is not None else os.getenv("STUDIO_CACHE_DAYS", "30")) * 86400
    keep = int(keep if keep is not None else os.getenv("STUDIO_KEEP_VERSIONS", "3"))
    home, cache = home or _studio_home(), cache or CACHE_HOME
    now = time.time()
    fresh = now - 3600
    freed, total, items = 0, 0, []                      # items: (mtime, path) that may go
    for out in sorted(home.iterdir()) if home.is_dir() else []:
        if not out.is_dir():
            continue
        try:
            live = _pid_alive(json.loads((out / "viewer.json").read_text()).get("pid"))
        except (OSError, ValueError):
            live = False
        vers = sorted((out / "versions").glob("v[0-9]*"))
        try:
            cur = out / "versions" / f"v{int(json.loads((out / 'view' / 'state.json').read_text())['current']):04d}"
        except (OSError, ValueError, KeyError, TypeError):
            cur = None
        for i, v in enumerate(vers):
            try:
                status = json.loads((v / "meta.json").read_text()).get("status")
            except (OSError, ValueError):
                status = None
            if status in FINISHED and v.stat().st_mtime < now - 60:
                freed += _shed(v)
            if not live and i < len(vers) - 1 and status in FINISHED and v != cur:
                if i < len(vers) - keep:
                    freed += _du(v)
                    shutil.rmtree(v, ignore_errors=True)
                else:
                    items.append((v.stat().st_mtime, v))
        freed += _drop_unlinked_designs(out)
        size = _du(out)
        total += size
        if live:
            continue
        try:
            src = Path((out / "source.txt").read_text().strip())
            edited = next(out.glob("*.py")).read_text() != src.read_text()
        except (OSError, StopIteration):
            edited = True
        if not edited:
            items.append((max([out.stat().st_mtime] + [v.stat().st_mtime for v in vers if v.exists()]), out))
    for f in cache.rglob("*") if cache.is_dir() else []:
        rel = f.relative_to(cache).as_posix()
        if not f.is_file() or "/" not in rel or rel.startswith(TIDY_KEEP):
            continue
        st_ = f.stat()
        total += st_.st_size
        items.append((st_.st_mtime, f))                 # ponytail: mtime as last use (reads do not touch it); a cache
    items.sort(key=lambda x: x[0])                      #  that is read often but never rewritten may go first
    for mt, f in items:
        if mt > fresh or not f.exists():
            continue
        if mt > now - age and total <= cap:
            break
        n = _du(f)
        shutil.rmtree(f, ignore_errors=True) if f.is_dir() else f.unlink(missing_ok=True)
        freed, total = freed + n, total - n
    for d in sorted((x for x in cache.rglob("*") if x.is_dir()), key=lambda x: -len(x.parts)) if cache.is_dir() else []:
        try:
            d.rmdir()                                   # (only empty folders)
        except OSError:
            pass
    return {"freed_mb": round(freed / 1024 ** 2), "total_mb": round(total / 1024 ** 2), "cap_mb": round(cap / 1024 ** 2)}


def tidy_later() -> None:
    threading.Thread(target=lambda: _quiet(tidy), daemon=True).start()


def _quiet(fn):
    try:
        return fn()
    except Exception:
        return None


DRAWING_JOBS: set = set()                               # ((out, n)): build sheets being drawn


def make_drawings(st, n: int) -> dict:
    """the version's workshop drawings (cad_bench.drawing_set: an assembly sheet with the parts list, a dimensioned sheet
    per unique part) into versions/vNNNN/drawings/, in the background; a 'drawings' event when they are done"""
    key, d = (str(st.out), n), st.vdir(n)
    if key in DRAWING_JOBS:
        return {"ok": True, "busy": True}
    DRAWING_JOBS.add(key)

    def run():
        try:
            env = {**os.environ, **({"STUDIO_PROGRAM_FILE": st.source} if st.source else {})}
            p = subprocess.run([sys.executable, "-m", "cad_bench.drawing_set", str(d / "program.py"), str(d / "drawings"),
                                display_name(st.source or st.program or "model")], cwd=str(BACKEND), env=env,
                               capture_output=True, timeout=1800)
            ok = p.returncode == 0 and (d / "drawings" / "index.json").exists()
            st.emit("drawings", v=n, ok=ok, error=None if ok else p.stderr.decode(errors="replace")[-600:])
        except Exception as e:
            st.emit("drawings", v=n, ok=False, error=f"{type(e).__name__}: {e}")
        finally:
            DRAWING_JOBS.discard(key)
    threading.Thread(target=run, daemon=True).start()
    return {"ok": True, "busy": True}


ASSEMBLY_JOBS: set = set()


def make_assembly(st, n: int) -> dict:
    """the version's assembly video (occ_services.assembly_anim: the parts fitted in ASSEMBLY order, in the viewer's
    colours) into versions/vNNNN/assembly.mp4 (a GIF without ffmpeg), in the background; an 'assembly' event when it is
    done. Made once per version (a version never changes)."""
    key, d = (str(st.out), n), st.vdir(n)
    have = next((f for f in (d / "assembly.mp4", d / "assembly.gif") if f.exists()), None)
    if have:
        return {"ok": True, "file": f"versions/{d.name}/{have.name}"}
    if key in ASSEMBLY_JOBS:
        return {"ok": True, "busy": True}
    ASSEMBLY_JOBS.add(key)

    def run():
        try:
            env = {**os.environ, **({"STUDIO_PROGRAM_FILE": st.source} if st.source else {})}
            p = subprocess.run([sys.executable, "-m", "occ_services.assembly_anim", str(d / "program.py"),
                                str(d / "assembly.mp4"), f"--colors={d / 'geom.json'}"], cwd=str(BACKEND), env=env,
                               capture_output=True, timeout=900)
            got = next((f for f in (d / "assembly.mp4", d / "assembly.gif") if f.exists()), None)
            st.emit("assembly", v=n, ok=bool(got), file=f"versions/{d.name}/{got.name}" if got else None,
                    error=None if got else p.stderr.decode(errors="replace")[-600:])
        except Exception as e:
            st.emit("assembly", v=n, ok=False, error=f"{type(e).__name__}: {e}")
        finally:
            ASSEMBLY_JOBS.discard(key)
    threading.Thread(target=run, daemon=True).start()
    return {"ok": True, "busy": True}


def code_hash(code: str) -> str:
    return hashlib.sha1(code.encode()).hexdigest()[:12]


def design_hash(files: Dict[str, bytes]) -> Optional[str]:
    """one hash of the SolidCraft designs a build reads ({path: bytes}), as code_hash is of its program: versions of
    a .sc design share the program's hash, this is what tells them apart (Undo, Restore, Diff, ``wait``)"""
    if not files:
        return None
    h = hashlib.sha1()
    for p, b in sorted(files.items()):
        h.update(str(p).encode() + b"\0" + b)
    return h.hexdigest()[:12]


def read_designs(paths) -> Dict[str, bytes]:
    """{path: bytes} of the design files that exist"""
    out = {}
    for p in paths:
        try:
            out[str(p)] = Path(p).read_bytes()
        except OSError:
            pass
    return out


def _design_diff(st: "Store", a: int, b: int) -> Optional[str]:
    """what changed in the SolidCraft designs from version a to version b (scraft.describe_diff: parameters, timeline
    features), None when b has no design or nothing in them changed"""
    sa, sb = (st.design_snapshots(a) if a else {}), st.design_snapshots(b)
    if not sb:
        return None
    lines = []
    for p, fb in sorted(sb.items()):
        fa = sa.get(p)
        if fa is None:
            lines.append(f"{Path(p).name}: the SolidCraft design (no earlier version of it)")
            continue
        if fa.read_bytes() == fb.read_bytes():
            continue
        try:
            if str(BACKEND / "occ_services") not in sys.path:
                sys.path.insert(0, str(BACKEND / "occ_services"))
            import scraft
            txt = scraft.describe_diff(scraft.diff(fa, fb, measure=False))
        except Exception as e:
            txt = f"changed ({type(e).__name__}: {e})"
        lines.append(f"{Path(p).name}:\n  " + "\n  ".join(txt.splitlines()))
    return "\n".join(lines) or None


def _atomic_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f".tmp{os.getpid()}_{threading.get_ident()}")
    tmp.write_text(text)
    os.replace(tmp, path)


def _read_json(path: Path, default=None):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return default


# ---------------------------------------------------------------------------------------------------------------
# The store: versions, the event stream, feedback bundles (everything the page and the agent share, all files)
# ---------------------------------------------------------------------------------------------------------------

class Store:
    def __init__(self, out: str, program: Optional[str] = None):
        self.out = Path(out).resolve()
        self.view = self.out / "view"
        self.versions_dir = self.out / "versions"
        self.fb_dir = self.out / "feedback"
        for d in (self.view, self.versions_dir, self.fb_dir):
            d.mkdir(parents=True, exist_ok=True)
        self.events = self.view / "events.jsonl"
        self.lock = threading.RLock()
        st = _read_json(self.view / "state.json", {}) or {}
        self.program = str(Path(program).resolve()) if program else st.get("program")
        if program and st.get("program") != self.program:
            with self.lock:
                _atomic_write(self.view / "state.json", json.dumps({**st, "program": self.program}, indent=1))

    @property
    def source(self) -> Optional[str]:
        """the program's original file (a gallery copy's source.txt names it), for its __file__: a program that reads
        files beside it (STEP imports, a sibling module) finds them from a copy or a version's program.py too"""
        f = self.out / "source.txt"
        return f.read_text().strip() if f.exists() else self.program

    @property
    def state(self) -> dict:
        """view/state.json, read each time: the viewer, agent_build --view and the CLI each write it"""
        return _read_json(self.view / "state.json", {}) or {}

    # -- events --
    def emit(self, kind: str, **data) -> dict:
        ev = {"t": _now(), "kind": kind, **data}
        line = json.dumps(ev, separators=(",", ":"), default=str) + "\n"
        with self.lock:
            with open(self.events, "a") as fh:
                fh.write(line)
        return ev

    def read_events(self, since: int = 0, most: int = 2000) -> dict:
        """events from byte ``since`` on (whole lines only); ``next`` is where the next read starts"""
        f = self.events
        if not f.exists():
            return {"events": [], "next": 0}
        size = f.stat().st_size
        if since > size:
            since = 0
        with open(f, "rb") as fh:
            fh.seek(since)
            data = fh.read(4 << 20)
        cut = data.rfind(b"\n") + 1
        evs, ends, used = [], [], 0
        for ln in data[:cut].split(b"\n")[:-1]:
            used += len(ln) + 1
            try:
                evs.append(json.loads(ln))
                ends.append(since + used)               # (each event's own end: the SSE id a reconnect resumes at)
            except ValueError:
                pass
            if len(evs) >= most:
                break
        return {"events": evs, "next": since + used, "ends": ends, "size": size}

    # -- state --
    def set_current(self, n: int) -> None:
        with self.lock:
            _atomic_write(self.view / "state.json", json.dumps({**self.state, "program": self.program, "current": n}, indent=1))

    # -- versions --
    def vdir(self, n: int) -> Path:
        return self.versions_dir / f"v{n:04d}"

    def version_numbers(self) -> List[int]:
        ns = []
        for p in self.versions_dir.glob("v[0-9][0-9][0-9][0-9]"):
            try:
                ns.append(int(p.name[1:]))
            except ValueError:
                pass
        return sorted(ns)

    def new_version(self, code: str, source: str, label: str = "", **extra) -> int:
        with self.lock:
            nums = self.version_numbers()
            n = (nums[-1] + 1) if nums else 1
            while True:                                  # (another process may take a number at the same time)
                d = self.vdir(n)
                try:
                    d.mkdir(parents=True)
                    break
                except FileExistsError:
                    n += 1
            (d / "program.py").write_text(code)
            meta = {"n": n, "created": _now(), "source": source, "label": label, "hash": code_hash(code),
                    "harness": harness_stamp(), "status": "queued", "stages": {}, "program": self.program, **extra}
            _atomic_write(d / "meta.json", json.dumps(meta, indent=1))
        return n

    def meta(self, n: int) -> dict:
        return _read_json(self.vdir(n) / "meta.json", {}) or {}

    def update_meta(self, n: int, **kw) -> dict:
        with self.lock:
            m = self.meta(n)
            for k, v in kw.items():
                if k == "stages" and isinstance(v, dict):
                    m.setdefault("stages", {}).update(v)
                else:
                    m[k] = v
            _atomic_write(self.vdir(n) / "meta.json", json.dumps(m, indent=1, default=str))
            return m

    # -- the SolidCraft designs a version was built from --
    def snapshot_designs(self, n: int, files: Dict[str, bytes]) -> Optional[str]:
        """the .sc designs the version's parts came from, as they were: versions/vNNNN/solidcraft/<name>.sc, with
        meta ``designs`` {name: path} and ``design_hash``. What Restore puts back, Diff reads and ``wait`` keys on."""
        if not files:
            return None
        d = self.vdir(n) / "solidcraft"
        d.mkdir(parents=True, exist_ok=True)
        blobs = self.out / "designs"                    # (one copy per distinct content, hard-linked into each version:
        blobs.mkdir(parents=True, exist_ok=True)        #  a 15 MB design saved once costs 15 MB once, not per build)
        names: Dict[str, str] = {}
        for p, b in sorted(files.items()):
            name = Path(p).name
            if name in names:                           # (two designs of one name, in different folders)
                name = f"{Path(p).parent.name}__{name}"
            blob = blobs / f"{hashlib.sha1(b).hexdigest()[:16]}-{name}"
            if not blob.exists():
                tmp = blob.with_name(blob.name + f".tmp{os.getpid()}")
                tmp.write_bytes(b)
                tmp.replace(blob)
            (d / name).unlink(missing_ok=True)
            try:
                os.link(blob, d / name)
            except OSError:                             # (a file system without hard links: its own copy)
                (d / name).write_bytes(b)
            names[name] = str(p)
        h = design_hash(files)
        self.update_meta(n, designs=names, design_hash=h)
        return h

    def design_snapshots(self, n: int) -> Dict[str, Path]:
        """{design path: its snapshot in version n}"""
        d = self.vdir(n) / "solidcraft"
        return {p: d / name for name, p in (self.meta(n).get("designs") or {}).items() if (d / name).exists()}

    def version_info(self, n: int) -> dict:
        d = self.vdir(n)
        m = self.meta(n)
        if not m:
            return {}
        geom = _read_json(d / "geom.json")
        summ = _read_json(d / "summary.json")
        rel = f"versions/{d.name}"
        imgs = [f"{rel}/{f}" for f in REVIEW_IMAGES if (d / f).exists()]
        pdfs = [f"{rel}/{p.relative_to(d)}" for p in sorted(d.glob("**/*.pdf")) if p.parent.name != "drawings"][:8]
        sheet = _read_json(d / "drawings" / "index.json")
        build = ({"pdf": f"{rel}/drawings/drawings.pdf", "parts": sheet.get("parts_list") or [],
                  "sheets": [{**{k: x.get(k) for k in ("kind", "name", "qty", "size", "material")},
                              "png": f"{rel}/drawings/{Path(x['png']).name}" if x.get("png") else None,
                              "svg": f"{rel}/drawings/{Path(x['png']).stem}.svg"
                              if x.get("png") and (d / "drawings" / f"{Path(x['png']).stem}.svg").exists() else None}
                             for x in sheet.get("sheets") or []]}
                 if sheet else {"busy": (str(self.out), n) in DRAWING_JOBS})
        return {**m, "dir": rel, "geom": geom, "summary": summ, "images": imgs, "pdfs": pdfs, "build_sheet": build,
                "param_parts": _read_json(d / "param_parts.json"), "param_values": self._param_values(d),
                "looks": [f"{rel}/{f.name}" for f in sorted(d.glob("look_*.png"))]}

    @staticmethod
    def _param_values(d: Path) -> dict:
        """the version's parameter values (the slider preview measures from them)"""
        try:
            return {p["name"]: p["value"] for p in params_of((d / "program.py").read_text())}
        except Exception:
            return {}

    def versions(self) -> List[dict]:
        out = []
        for n in self.version_numbers():
            m = self.meta(n)
            if m and m.get("status") == "superseded" and not (self.vdir(n) / "geom.json").exists():
                continue                                # (stopped before it had geometry: nothing to look at)
            if m:
                nf = m.get("n_feedback")
                if nf is None and m.get("status") == "done":    # (older versions: from their summary, once)
                    sm = _read_json(self.vdir(n) / "summary.json")
                    nf = len(sm.get("feedback") or []) if sm else None
                out.append({k: m.get(k) for k in ("n", "created", "source", "label", "hash", "status", "stages",
                                                   "error", "feedback", "seconds", "tier", "parent", "design_hash")}
                           | {"n_feedback": nf})
        return out

    # -- feedback --
    def feedback_ids(self) -> List[str]:
        return sorted(p.name for p in self.fb_dir.glob("fb_[0-9][0-9][0-9][0-9]") if (p / "bundle.json").exists())

    def feedback(self, fid: str) -> dict:
        return _read_json(self.fb_dir / fid / "bundle.json", {}) or {}

    def save_feedback(self, body: dict) -> dict:
        """a submitted annotation: the bundle (JSON), the marked and the clean view (PNG), an event"""
        import base64
        with self.lock:
            ids = self.feedback_ids()
            k = (int(ids[-1][3:]) + 1) if ids else 1
            while True:
                fid = f"fb_{k:04d}"
                d = self.fb_dir / fid
                try:
                    d.mkdir(parents=True)
                    break
                except FileExistsError:
                    k += 1
        files = {}
        for key, name in (("image_marked", "marked.png"), ("image_clean", "clean.png")):
            v = body.pop(key, None)
            if isinstance(v, str) and v.startswith("data:image/png;base64,"):
                (d / name).write_bytes(base64.b64decode(v.split(",", 1)[1]))
                files[key[6:]] = str(d / name)
        marks = [_clean_mark(m) for m in (body.get("marks") or []) if isinstance(m, dict)][:60]
        pins = [_clean_pin(p) for p in (body.get("pins") or []) if isinstance(p, dict)][:60]
        version = body.get("version")
        b = {"id": fid, "created": _now(), "status": "pending", "text": str(body.get("text") or "").strip()[:8000],
             "version": version, "program": self.program, "camera": body.get("camera"),
             "selected": [str(x) for x in (body.get("selected") or [])][:50], "marks": marks, "pins": pins,
             "view": body.get("view") or {}, "images": files, "apply": body.get("apply") or "agent"}
        b["parts"] = _parts_of(marks, pins, b["selected"])
        b["instruction"] = instruction_text(b, self.out)
        _atomic_write(d / "bundle.json", json.dumps(b, indent=1))
        self.emit("feedback", id=fid, text=b["text"][:400], parts=[p["name"] for p in b["parts"]][:12],
                  version=version, apply=b["apply"])
        return b

    def set_feedback(self, fid: str, **kw) -> dict:
        with self.lock:
            b = self.feedback(fid)
            if not b:
                raise KeyError(fid)
            b.update(kw)
            _atomic_write(self.fb_dir / fid / "bundle.json", json.dumps(b, indent=1))
            return b

    def take_next(self, peek: bool = False) -> Optional[dict]:
        with self.lock:
            for fid in self.feedback_ids():
                b = self.feedback(fid)
                if b.get("status") == "pending" and b.get("apply") not in ("ai", "chat"):
                    if not peek:
                        b = self.set_feedback(fid, status="taken", taken=_now())
                        self.emit("feedback_taken", id=fid)
                    return b
        return None


def _num(v, d=0.0) -> float:
    try:
        f = float(v)
        return f if f == f and abs(f) < 1e9 else d
    except (TypeError, ValueError):
        return d


def _clean_mark(m: dict) -> dict:
    """a drawn mark as the page sends it: kind, colour, its screen points (0..1 of the view), the parts under it with
    the share of the samples that hit each, the 3D points (model mm) it covers, and its centre"""
    parts = []
    for p in (m.get("parts") or [])[:30]:
        if isinstance(p, dict) and p.get("name"):
            parts.append({"name": str(p["name"])[:120], "share": round(_num(p.get("share")), 3),
                          **({"bought": True} if p.get("bought") else {})})
    pts = [[round(_num(c), 2) for c in q[:3]] for q in (m.get("points3d") or [])[:40] if isinstance(q, (list, tuple))]
    c = m.get("center3d")
    return {"kind": str(m.get("kind") or "pen")[:12], "color": str(m.get("color") or "")[:16],
            "points2d": [[round(_num(q[0]), 4), round(_num(q[1]), 4)] for q in (m.get("points2d") or [])[:400]
                         if isinstance(q, (list, tuple)) and len(q) >= 2],
            "parts": parts, "points3d": pts,
            "center3d": [round(_num(x), 2) for x in c[:3]] if isinstance(c, (list, tuple)) else None,
            "note": str(m.get("note") or "")[:2000]}


def _clean_pin(p: dict) -> dict:
    pt = p.get("point") or []
    nm = p.get("normal") or []
    return {"part": str(p.get("part") or "")[:120] or None, "point": [round(_num(x), 2) for x in pt[:3]],
            "normal": [round(_num(x), 3) for x in nm[:3]] if nm else None, "note": str(p.get("note") or "")[:2000]}


def _parts_of(marks, pins, selected) -> List[dict]:
    """the parts the feedback is about, most-marked first"""
    score: Dict[str, float] = {}
    for m in marks:
        for p in m["parts"]:
            score[p["name"]] = score.get(p["name"], 0.0) + max(p["share"], 0.05)
    for p in pins:
        if p.get("part"):
            score[p["part"]] = score.get(p["part"], 0.0) + 1.0
    for s in selected:
        score[s] = score.get(s, 0.0) + 0.5
    return [{"name": n, "weight": round(w, 3)} for n, w in sorted(score.items(), key=lambda kv: -kv[1])]


def instruction_text(b: dict, out: Optional[Path] = None) -> str:
    """the bundle in words, for the agent (and the LLM edit): what was marked where, and the suggestion"""
    lines = []
    v = b.get("version")
    lines.append(f"Feedback {b['id']} on version v{int(v):04d} of {Path(b.get('program') or '?').name}."
                 if isinstance(v, int) else f"Feedback {b['id']}.")
    if b.get("text"):
        lines.append(f"The suggestion: {b['text']}")
    kinds = {"circle": "circled", "box": "boxed", "pen": "scribbled over", "arrow": "pointed an arrow at",
             "lasso": "circled"}
    img = (b.get("view") or {}).get("image")
    if img:
        lines.append(f"The marks are on the review image {img}"
                     + (f" ({out / img})" if out else "") + ", not on the 3D view: positions are fractions of its width / height.")
    for k, m in enumerate(b.get("marks") or [], 1):
        what = kinds.get(m["kind"], "marked")
        if img and not m["parts"]:
            xs, ys = [q[0] for q in m["points2d"]] or [0], [q[1] for q in m["points2d"]] or [0]
            at = (m["points2d"][-1] if m["kind"] == "arrow" else [(min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2])
            lines.append(f"Mark {k}: {what} a spot at ({round(100 * at[0])} %, {round(100 * at[1])} %) of the image"
                         f" (spanning {round(100 * (max(xs) - min(xs)))} x {round(100 * (max(ys) - min(ys)))} %).")
            continue
        ps = ", ".join(f"'{p['name']}' ({round(100 * p['share'])} %{', bought: a reference, change around it' if p.get('bought') else ''})"
                       for p in m["parts"][:6]) or "empty space (no part)"
        at = f" around ({', '.join(f'{x:g}' for x in m['center3d'])}) mm" if m.get("center3d") else ""
        note = f": \"{m['note']}\"" if m.get("note") else ""
        lines.append(f"Mark {k}: {what} {ps}{at}{note}.")
    for k, p in enumerate(b.get("pins") or [], 1):
        at = ", ".join(f"{x:g}" for x in p["point"]) if p.get("point") else "?"
        lines.append(f"Pin {k} on '{p.get('part') or '?'}' at ({at}) mm"
                     + (f", surface normal ({', '.join(f'{x:g}' for x in p['normal'])})" if p.get("normal") else "")
                     + (f": \"{p['note']}\"" if p.get("note") else "") + ".")
    pose = (b.get("view") or {}).get("pose") or {}
    if pose:
        lines.append("It was drawn on the design POSED in the viewer (JOINTS moved, not rebuilt): "
                     + ", ".join(f"{k} = {_num(v):g}" for k, v in pose.items())
                     + ". The 3D points above are in the program's own (unposed) coordinates.")
    if b.get("selected"):
        lines.append("Parts selected when it was sent: " + ", ".join(f"'{s}'" for s in b["selected"]) + ".")
    if b.get("images", {}).get("marked"):
        lines.append(f"The view with the markup: {b['images']['marked']} (camera in bundle.json).")
    if out is not None and isinstance(v, int):           # (the same version from every side, for context)
        vd = Path(out) / "versions" / f"v{v:04d}"
        more = [str(vd / f) for f in ("views_color.png", "render.png") if (vd / f).exists()]
        if more:
            lines.append("That version from every side: " + ", ".join(more) + ".")
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------------------------
# Builds: geometry first (a warm worker), then the checks and the renders in parallel; the newest build wins
# ---------------------------------------------------------------------------------------------------------------

class GeomWorker:
    """``studio_view_geom`` kept warm (build123d imported). A cancelled job kills only the job's forked child, so the
    worker stays warm; if the worker itself dies a new one is started (an import, ~2 s)."""

    def __init__(self):
        self.proc: Optional[subprocess.Popen] = None
        self.child: Optional[int] = None
        self._is_ready = False
        self._lock = threading.Lock()
        self._run_lock = threading.Lock()
        threading.Thread(target=self._ready, daemon=True).start()     # (warm before the first job)

    def _start(self) -> subprocess.Popen:
        env = dict(os.environ)
        if sys.platform == "darwin":                    # (fork after frameworks load aborts on macOS without this)
            env.setdefault("OBJC_DISABLE_INITIALIZE_FORK_SAFETY", "YES")
        return subprocess.Popen([sys.executable, "-m", "cad_bench.studio_view_geom"], cwd=str(BACKEND), env=env,
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                                bufsize=1, start_new_session=True)

    def _ready(self) -> subprocess.Popen:
        with self._lock:
            if self.proc is not None and self.proc.poll() is None and self._is_ready:
                return self.proc
            p = self._start()
            while True:                                # wait for its "ready" line
                ln = p.stdout.readline()
                if not ln:
                    raise RuntimeError("the geometry worker did not start (is build123d installed?)")
                if '"ready"' in ln:
                    break
            self.proc, self._is_ready = p, True
            return p

    def run(self, job: dict, cancelled) -> dict:
        with self._run_lock:                            # (one job on the pipe at a time)
            return self._run(job, cancelled)

    def _run(self, job: dict, cancelled) -> dict:
        p = self._ready()
        p.stdin.write(json.dumps(job) + "\n")
        p.stdin.flush()
        while True:
            ln = p.stdout.readline()
            if not ln:
                self.proc = None
                return {"ok": False, "error": "geometry worker exited", "cancelled": cancelled()}
            if ln.startswith('{"child"'):
                self.child = json.loads(ln)["child"]
                if cancelled():                         # (cancelled before the child was known: kill it now)
                    self.cancel()
            elif ln.startswith('{"reply"'):
                self.child = None
                return json.loads(ln)["reply"]

    def cancel(self):
        c = self.child
        if c:
            try:
                os.kill(c, signal.SIGKILL)
            except OSError:
                pass

    def close(self):
        for p in (self.proc,):
            if p is not None and p.poll() is None:
                try:
                    p.kill()
                except OSError:
                    pass


def _kill_tree(p: subprocess.Popen) -> None:
    try:
        os.killpg(p.pid, signal.SIGKILL) if hasattr(os, "killpg") else p.kill()
    except OSError:
        pass


class Builder:
    """one build at a time; a new request stops the running one (its version is marked superseded)"""

    def __init__(self, store: Store, full: bool = False, renders: bool = True, checks: bool = True):
        self.store = store
        self.full = full
        self.renders = renders
        self.checks = checks
        self.geom = GeomWorker()                          # (warm from the start: the first build pays no import)
        self.cv = threading.Condition()
        self.pending: Optional[dict] = None
        self.running: Optional[dict] = None
        self.procs: List[subprocess.Popen] = []
        self.last_hash: Optional[str] = None
        self.stop = False
        self.no_session = os.getenv("STUDIO_VIEW_SESSION", "1") == "0"   # (set when a warm session stalls)
        self.on_done = None                              # (the viewer's hooks: a version built / a new request)
        self.on_request = None
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def request(self, code: str, source: str, label: str = "", **extra) -> Optional[int]:
        h = code_hash(code)
        if self.on_request:
            try:
                self.on_request()
            except Exception:
                pass
        with self.cv:
            if (self.running and self.running["hash"] == h and not self.running.get("cancelled") and not self.pending
                    and not extra.get("force")):
                return self.running["n"]
            extra.setdefault("parent", self.store.state.get("current"))   # (the version it was made from)
            designs = extra.pop("designs", None)        # ({path: bytes}: the SolidCraft designs as they are now)
            n = self.store.new_version(code, source, label, **{k: v for k, v in extra.items() if k != "force"})
            if designs:
                self.store.snapshot_designs(n, designs)
            if self.pending:                              # (an unstarted request is replaced)
                self.store.update_meta(self.pending["n"], status="superseded")
            self.pending = {"n": n, "code": code, "hash": h, "source": source,
                            **({"geometry_only": True} if extra.get("geometry_only") else {})}
            self.last_hash = h
            self._cancel_running()
            self.store.emit("build", v=n, source=source, label=label, hash=h)
            self.cv.notify()
        return n

    def _cancel_running(self):
        r = self.running
        if not r:
            return
        r["cancelled"] = True
        if self.geom:
            self.geom.cancel()
        for p in list(self.procs):
            _kill_tree(p)

    def busy(self) -> Optional[dict]:
        r = self.running or self.pending
        return {"n": r["n"], "source": r["source"]} if r else None

    def _loop(self):
        while not self.stop:
            with self.cv:
                while self.pending is None and not self.stop:
                    self.cv.wait(1.0)
                if self.stop:
                    return
                job, self.pending = self.pending, None
                job["cancelled"] = False
                self.running = job
            try:
                self._build(job)
            except Exception as e:
                self.store.update_meta(job["n"], status="error", error=f"viewer: {type(e).__name__}: {e}")
                self.store.emit("build_done", v=job["n"], status="error", error=str(e)[:300])
                traceback.print_exc()
            finally:
                with self.cv:
                    self.running = None

    def _stage(self, n, name, message="", **kw):
        self.store.update_meta(n, status=name, stages={name: {"start": _now()}})
        self.store.emit("stage", v=n, stage=name, message=message, **kw)

    def _build(self, job: dict):
        st, n = self.store, job["n"]
        d = st.vdir(n)
        t0 = time.time()
        cancelled = lambda: job.get("cancelled")
        free = _disk_free_mb(d)
        if free is not None and free < float(os.getenv("STUDIO_VIEW_WARN_FREE_MB", "1000")):
            st.emit("say", text=f"Low disk: {free:.0f} MB free. Builds and checks may fail. {DISK_FULL_HELP}")
        # 1. geometry, and the checks from the start: they read only the program, and run their own build of it,
        #    so waiting for the geometry first added its whole time to every verdict (the robot dog: 12 of 62 s)
        res: Dict[str, Any] = {}
        early = None
        if self.checks and not job.get("geometry_only") and os.getenv("STUDIO_VIEW_EARLY_CHECKS", "1") != "0":
            early = threading.Thread(target=self._checks, args=(job, res), daemon=True)
            early.start()
        self._stage(n, "geometry", "Building the model...")
        if self.geom is None:
            self.geom = GeomWorker()
        mem = float(os.getenv("STUDIO_FULL_MEM_GB" if self.full else "STUDIO_QUICK_MEM_GB", "8" if self.full else "4"))
        gjob = {"code": job["code"], "out_dir": str(d), "deflection": 0.05, "mem_gb": mem, "program_file": st.source,
                "cpu_s": int(os.getenv("STUDIO_BUILD_TIMEOUT", "240")), **({"no_session": True} if self.no_session else {})}
        stall = {"hit": False}
        if not self.no_session:                         # (a warm session that stops answering: the local fork instead)
            def watch_stall():
                limit = float(os.getenv("STUDIO_VIEW_SESSION_STALL_S", "120"))
                while time.time() - t0 < limit:
                    if stall.get("done") or cancelled():
                        return
                    time.sleep(0.5)
                if not stall.get("done") and not cancelled():
                    stall["hit"] = True
                    self.geom.cancel()
                    for _ in range(20):                 # (a job whose pipes a leftover process holds does not end on
                        if stall.get("done"):           #  its kill: the worker itself is restarted)
                            return
                        time.sleep(0.5)
                    self.geom.close()
            threading.Thread(target=watch_stall, daemon=True).start()
        def tail_parts():                               # (each part as the worker writes it: the page shows it at once)
            f, pos = d / "parts_stream.jsonl", 0
            while not stall.get("done") and not cancelled():
                try:
                    with open(f, "rb") as fh:
                        fh.seek(pos)
                        chunk = fh.read()
                except OSError:
                    chunk = b""
                cut = chunk.rfind(b"\n") + 1
                for ln in chunk[:cut].splitlines():
                    try:
                        st.emit("part", v=n, dir=f"versions/{d.name}", **json.loads(ln))
                    except ValueError:
                        pass
                pos += cut
                time.sleep(0.08)
        threading.Thread(target=tail_parts, daemon=True).start()
        rep = self.geom.run(gjob, cancelled)
        stall["done"] = True
        if stall["hit"] and not cancelled():
            self.no_session = True
            st.emit("say", text="The warm session did not answer in time: building this version (and the next ones) "
                                "in the viewer's own worker instead.")
            rep = self.geom.run({**gjob, "no_session": True}, cancelled)
        if cancelled():
            st.update_meta(n, status="superseded")
            st.emit("build_done", v=n, status="superseded")
            return
        gs = round(time.time() - t0, 2)
        if not rep.get("ok") and early is not None:     # (a program that does not build: its checks say nothing more)
            job["checks_stop"] = True
            for p in list(self.procs):
                _kill_tree(p)
            early.join(10)
        if not rep.get("ok"):
            st.update_meta(n, status="error", error=rep.get("error"), traceback=rep.get("traceback"),
                           seconds={"geometry": gs})
            st.emit("build_done", v=n, status="error", error=rep.get("error"), traceback=(rep.get("traceback") or "")[-3000:])
            return
        st.set_current(n)
        st.update_meta(n, stages={"geometry": {"end": _now(), "seconds": gs}}, seconds={"geometry": gs})
        scs = [f for f in rep["manifest"].get("deps") or [] if f.endswith(".sc")]
        if scs and not st.meta(n).get("designs"):        # (the first build of a SolidCraft design: as it is now)
            st.snapshot_designs(n, read_designs(scs))
        st.emit("geometry", v=n, seconds=gs, parts=len(rep["manifest"]["parts"]), program_s=rep["manifest"]["seconds"].get("program"))
        if job.get("geometry_only"):                     # (an agent_build round's preview: its own run checks it and
            st.update_meta(n, status="checks")           #  publishes into this version when done)
            self._stage(n, "agent", "Claude's round: checking the design...")
            return
        # 2. checks and renders, in parallel
        threads = [early] if early is not None else []
        if self.checks and early is None:
            threads.append(threading.Thread(target=self._checks, args=(job, res), daemon=True))
        if self.renders:
            threads.append(threading.Thread(target=self._renders, args=(job, res), daemon=True))
        if threads:
            self._stage(n, "checks" if self.checks else "renders",
                        "Checking the design..." if self.checks else "Rendering...")
        for t in threads:
            if t is not early:
                t.start()
        for t in threads:
            t.join()
        if cancelled():
            st.update_meta(n, status="superseded")
            st.emit("build_done", v=n, status="superseded")
            return
        m = st.meta(n)
        secs = {**(m.get("seconds") or {}), **{k: v for k, v in res.items() if k.endswith("_s")}, "total": round(time.time() - t0, 1)}
        status = "error" if res.get("checks_error") else "done"
        st.update_meta(n, status=status, seconds=secs, tier="full" if self.full else "quick",
                       **({"error": res["checks_error"]} if res.get("checks_error") else {}))
        st.emit("build_done", v=n, status=status, seconds=secs, n_feedback=res.get("n_feedback"))
        tidy_later()
        if self.on_done and status == "done" and not self.pending:
            try:
                self.on_done(n)
            except Exception:
                pass

    def _popen(self, args, job=None, **kw) -> subprocess.Popen:
        env = {**os.environ, **({"STUDIO_PROGRAM_FILE": self.store.source} if self.store.source else {})}
        p = subprocess.Popen(args, cwd=str(BACKEND), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                             start_new_session=True, env=kw.pop("env", env), **kw)
        self.procs.append(p)
        if job is not None and job.get("cancelled"):    # (the cancel came between the check and the start)
            _kill_tree(p)
        return p

    def _checks(self, job, res):
        st, n = self.store, job["n"]
        d = st.vdir(n)
        t = time.time()
        args = [sys.executable, "-m", "cad_bench.studio_view", "_checks", str(d / "program.py"), str(d / "checks")]
        if self.full:
            args.append("--full")
        p = self._popen(args, job)
        summ, err = None, []
        threading.Thread(target=lambda: err.append(p.stderr.read()), daemon=True).start()
        def watchdog():                                 # (a full disk can leave the checks hanging, not failing)
            while p.poll() is None and not job.get("cancelled"):
                free = _disk_free_mb(d)
                if free is not None and free < float(os.getenv("STUDIO_VIEW_MIN_FREE_MB", "300")):
                    job["disk_full"] = round(free)
                    _kill_tree(p)
                    return
                time.sleep(3)
        threading.Thread(target=watchdog, daemon=True).start()
        for raw in p.stdout:                            # (EV lines while the checks run, then the SUMMARY)
            line = raw.decode(errors="replace")
            if job.get("cancelled"):
                break
            if line.startswith("EV "):
                try:
                    e = json.loads(line[3:])
                except ValueError:
                    continue
                kind = e.pop("kind", "check_step")
                st.emit(kind, v=n, **e)
            elif line.startswith("SUMMARY "):
                try:
                    summ = json.loads(line[8:])
                except ValueError:
                    summ = None
        if job.get("cancelled"):
            _kill_tree(p)
        p.wait()
        if p in self.procs:
            self.procs.remove(p)
        if job.get("cancelled") or job.get("checks_stop"):
            return
        res["checks_s"] = round(time.time() - t, 1)
        if not isinstance(summ, dict):
            tail = (err[0] if err else b"").decode(errors="replace")[-600:]
            if job.get("disk_full") is not None or "No space left on device" in tail or "ENOSPC" in tail:
                free = _disk_free_mb(d)
                res["checks_error"] = (f"The disk is full ({free:.0f} MB free): the checks could not finish. " if free is not None
                                       else "The disk is full: the checks could not finish. ") + DISK_FULL_HELP
            else:
                res["checks_error"] = f"agent_build gave no verdict (exit {p.returncode}): {tail}"
            st.emit("checks", v=n, ok=False, error=res["checks_error"])
            return
        _atomic_write(d / "summary.json", json.dumps(summ, indent=1, default=str))
        res["n_feedback"] = len(summ.get("feedback") or [])
        st.update_meta(n, stages={"checks": {"end": _now(), "seconds": res["checks_s"]}}, n_feedback=res["n_feedback"])
        st.emit("checks", v=n, ok=bool(summ.get("ok")), n_feedback=res["n_feedback"],
                n_advisory=len(summ.get("advisory") or []), seconds=res["checks_s"], exit_code=summ.get("exit_code"))

    def _renders(self, job, res):
        st, n = self.store, job["n"]
        d = st.vdir(n)
        t = time.time()
        p = self._popen([sys.executable, "-m", "cad_bench.studio_view", "_render", str(d)], job)
        threading.Thread(target=p.stderr.read, daemon=True).start()
        for raw in p.stdout:                            # ("LOOK s": the first look is on disk: shown at once)
            if raw.startswith(b"LOOK ") and not job.get("cancelled") and (d / "look.png").exists():
                st.emit("renders", v=n, images=[f"versions/{d.name}/{f}" for f in REVIEW_IMAGES if (d / f).exists()],
                        seconds=round(time.time() - t, 1), first_look=True)
        p.wait()
        self.procs.remove(p)
        if job.get("cancelled"):
            return
        res["renders_s"] = round(time.time() - t, 1)
        imgs = [f"versions/{d.name}/{f}" for f in REVIEW_IMAGES if (d / f).exists()]
        st.update_meta(n, stages={"renders": {"end": _now(), "seconds": res["renders_s"]}})
        st.emit("renders", v=n, images=imgs, seconds=res["renders_s"])

    def close(self):
        self.stop = True
        self._cancel_running()
        with self.cv:
            self.cv.notify()
        if self.geom:
            self.geom.close()


def _round_with_events(ab, prog: str, out: str, quick: bool, events_path: str):
    """agent_build's round without renders, as its main() does it (studio.build with the program's plan, then
    agent_build.summarize: the same verdict), with the runner's event stream on (``events_path``: the check graph
    writes a line as each check ends). Used where agent_build has no run_round yet."""
    import asyncio
    from occ_services import check_plan, studio
    code = Path(prog).read_text()
    plan = check_plan.plan_for(code)
    prog_file = os.environ.get("STUDIO_PROGRAM_FILE") or str(Path(prog).resolve())   # the program's __file__ in the runner
    res = asyncio.run(studio.build(code, Path(out), quick=quick, flags={"program_file": prog_file, **plan.job_flags(), "events_path": events_path}))
    summary = {"ok": bool(res.get("ok")), "tier": "quick" if quick else "full", "error": res.get("error"),
               "timings": res.get("timings")}
    if not res.get("ok"):
        summary["traceback"] = (res.get("traceback") or "")[-2500:]
        return summary, 1
    ab.summarize(res, summary, plan, code)
    if quick and not summary["feedback"]:
        summary["next"] = ("quick checks clean; the feature audit, screw access, FEA and the full joint sweep did not run: "
                           "build once more with --full before calling it done")
    if not summary["feedback"]:
        summary["next_tools"] = plan.next_tools()
    first = ("ok", "tier", "error", "plan", "feedback", "advisory", "by_check", "next", "next_tools", "review_views", "traceback")
    summary = {**{k: summary[k] for k in first if k in summary}, **{k: v for k, v in summary.items() if k not in first}}
    return summary, (2 if summary["feedback"] else (3 if quick else 0))


def checks_round(prog: str, out: str, full: bool = False) -> int:
    """(internal: ``studio_view _checks prog out [--full]``) agent_build's round without renders, its verdict on
    stdout as ``SUMMARY {json}``. Where the harness streams the runner's events (agent_build.run_round with the
    runner's ``events_path``: the warm-runner session's watch API), each check step's findings so far are printed as
    ``EV {json}`` lines as the step ends, so the page shows findings while the slow checks still run; otherwise the
    one verdict at the end (the same round either way: agent_build's own code decides every finding)."""
    import contextlib
    import io
    sys.path.insert(0, str(BACKEND / "occ_services"))
    with contextlib.redirect_stdout(sys.stderr):
        from cad_bench import agent_build as ab
        from occ_services import check_plan, studio
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)

    real_out = sys.stdout                               # (redirect_stdout is process-wide: the relay thread writes here)
    lock = threading.Lock()

    def ev(kind, **kw):
        with lock:
            real_out.write("EV " + json.dumps({"kind": kind, **kw}, default=str) + "\n")
            real_out.flush()

    streams = hasattr(ab, "run_round") or (BACKEND / "occ_services" / "check_graph.py").exists()
    if streams:
        evp = out_p / "runner_events.jsonl"
        if evp.exists():
            evp.unlink()
        plan = check_plan.plan_for(Path(prog).read_text())
        stop = threading.Event()

        def relay():
            pos, partial, buf, last = 0, {}, b"", [None]
            while True:
                data = b""
                if evp.exists():
                    with open(evp, "rb") as fh:
                        fh.seek(pos)
                        data = fh.read()
                    pos += len(data)
                buf += data
                while b"\n" in buf:
                    ln, buf = buf.split(b"\n", 1)
                    try:
                        rec = json.loads(ln)
                    except ValueError:
                        continue
                    if rec.get("event") == "check":
                        partial.update(rec.get("result") or {})
                        try:                                     # (no redirect from this thread: it swaps the
                            sp = check_plan.split(dict(partial), plan, studio.check_feedback)   # process's stdout;
                            #  a stray print here is not an "EV" / "SUMMARY" line: the viewer skips it)
                            fb, adv = sp.get("feedback") or [], sp.get("advisory") or []
                            key = json.dumps([fb, adv], default=str)
                            if key != last[0] or (rec.get("seconds") or 0) >= 0.5 or rec.get("status"):
                                last[0] = key                    # (only news: a finding, a slow step, a graph node)
                                ev("check_step", step=rec.get("step"), seconds=rec.get("seconds"), feedback=fb, advisory=adv,
                                   status=rec.get("status"))
                        except Exception:
                            ev("check_step", step=rec.get("step"), seconds=rec.get("seconds"))
                    elif rec.get("event") in ("program", "built"):
                        ev("runner", event=rec["event"], seconds=rec.get("seconds"))
                    elif rec.get("event") == "graph":     # (the check graph: what will run, what is already known)
                        nodes = rec.get("nodes") or []
                        ev("check_graph", n=len(nodes), cached=sum(1 for x in nodes if x.get("cached")))
                    elif rec.get("event") == "prelim":    # (a first coarse answer before the exact pass)
                        ev("check_prelim", check=rec.get("check"), parts=rec.get("parts"), pairs=rec.get("pairs"),
                           note=rec.get("note"), certain=rec.get("certain"))
                    elif rec.get("event") == "previous":  # (the last round's answer for a node that runs again)
                        n_fb = None
                        try:
                            sp = check_plan.split(dict(rec.get("result") or {}), plan, studio.check_feedback)
                            n_fb = len(sp.get("feedback") or [])
                        except Exception:
                            pass
                        ev("check_previous", step=rec.get("step"), checks=rec.get("checks"), n_feedback=n_fb)
                    elif rec.get("event") == "graph_done":
                        ev("check_graph_done", wall_s=rec.get("wall_s"), ran=rec.get("ran"), cached=rec.get("cached"))
                if stop.is_set() and not data:
                    return
                time.sleep(0.2)

        th = threading.Thread(target=relay, daemon=True)
        th.start()
        try:
            with contextlib.redirect_stdout(sys.stderr):
                if hasattr(ab, "run_round"):
                    summary, rc = ab.run_round(prog, out, render=False, quick=not full,
                                               job_extra={"events_path": str(evp), "skip_model_glb": True,
                                                          "export_stl": False})
                else:
                    summary, rc = _round_with_events(ab, prog, out, not full, str(evp))
        finally:
            stop.set()
            th.join(5)
    else:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = ab.main(prog, out, render=False, quick=not full)
        txt = buf.getvalue()
        i = txt.find("{")
        try:
            summary = json.loads(txt[i:]) if i >= 0 else {"ok": False, "error": "agent_build printed no verdict"}
        except ValueError:
            summary = {"ok": False, "error": "agent_build's verdict did not parse", "stdout": txt[-1500:]}
    summary["exit_code"] = rc
    with lock:
        real_out.write("SUMMARY " + json.dumps(summary, default=str) + "\n")
        real_out.flush()
    return 0


def render_version(vdir: str) -> int:
    """(internal) the review images of a version from its geometry: render.png, views_color.png, views.png,
    exploded.png, closeups.png (studio.render_outputs, as agent_build makes them)"""
    import contextlib
    d = Path(vdir)
    man = _read_json(d / "geom.json", {}) or {}
    sys.path.insert(0, str(BACKEND / "occ_services"))
    with contextlib.redirect_stdout(sys.stderr):
        from occ_services import studio
        from occ_services.render_mesh import parse_colors
        parts = [{"name": p["name"], "glb": p["glb"]} for p in man.get("parts") or [] if p.get("glb")]
        bought = [p["name"] for p in man.get("parts") or [] if p.get("purchased")]
        colors = parse_colors({p["name"]: p["color"] for p in man.get("parts") or [] if p.get("color_declared")})
        try:                                             # the first look: the look tier's five views of the parts,
            from cad_bench.agent_build import _glb_colour_items, _look_sheet   # seconds in, before the review sheets
            from occ_services.printability import load_glb_part
            t0 = time.time()
            items = [it for p in man.get("parts") or [] if p.get("glb") and (d / p["glb"]).exists()
                     for it in _glb_colour_items(load_glb_part(str(d / p["glb"])),      # (as agent_build's first look:
                                                 p.get("color") if p.get("color_declared") else None)]   # COLORS, else
            #                                                                   the part's own colours, else grey)
            if items:
                _look_sheet(items).save(d / "look.png")
                print(f"LOOK {time.time() - t0:.1f}", file=sys.__stdout__, flush=True)
        except Exception as e:                           # noqa: BLE001 - the review sheets follow
            print(f"first look skipped: {type(e).__name__}: {e}", file=sys.stderr)
        if not (d / "model.stl").exists():               # (render_outputs reads the whole model from model.stl)
            import trimesh
            from occ_services.printability import load_glb_part
            ms = [load_glb_part(str(d / p["glb"])) for p in parts if (d / p["glb"]).exists()]
            if ms:
                trimesh.util.concatenate(ms).export(str(d / "model.stl"))
        studio.render_outputs(d, Path(man.get("title") or "model").stem, parts, bought, colors)
    return 0


# ---------------------------------------------------------------------------------------------------------------
# The LLM edit (optional, ANTHROPIC_API_KEY): the feedback applied through Studio's edit prompt, then rebuilt
# ---------------------------------------------------------------------------------------------------------------

def llm_available() -> bool:
    return bool(os.getenv("ANTHROPIC_API_KEY"))


def _wait_version(store: Store, n: int, stage: str = "geometry", timeout: float = 900.0) -> dict:
    """the version's meta once ``stage`` ("geometry": the program ran; "done": checks too) is over, or it failed"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        m = store.meta(n)
        st_ = m.get("status")
        if st_ in ("done", "error", "superseded") or (stage == "geometry" and (m.get("stages") or {}).get("geometry", {}).get("end")):
            return m
        time.sleep(0.3)
    return store.meta(n)


def _apply_code(store: Store, builder: Builder, code: str, label: str, fid: str) -> int:
    """request the build first (so the watcher, seeing the same hash, does not build it again), then save the file"""
    code = code if code.endswith("\n") else code + "\n"
    n = builder.request(code, "llm", label, feedback=fid)
    Path(store.program).write_text(code)
    return n


AI_REVIEW_S = float(os.getenv("STUDIO_AI_REVIEW_S", "2.5"))
_AI_GATES: Dict[str, dict] = {}                        # feedback id -> {"event", "decision"}: the page's hold / apply / discard


def _review_diff(store: Store, fid: str, old: str, new: str, note: str) -> bool:
    """the model's edit as a diff on the page before it is built: applied after AI_REVIEW_S seconds unless the person
    holds it (then it waits for Apply or Discard, up to 10 minutes). True = build it."""
    import difflib
    d = list(difflib.unified_diff(old.splitlines(), new.splitlines(), "before", "after", n=2, lineterm=""))
    gate = {"event": threading.Event(), "decision": None}
    _AI_GATES[fid] = gate
    store.emit("ai_diff", id=fid, diff="\n".join(d[:3000]), note=note[:300], seconds=AI_REVIEW_S,
               added=sum(1 for x in d if x.startswith("+") and not x.startswith("+++")),
               removed=sum(1 for x in d if x.startswith("-") and not x.startswith("---")))
    try:
        gate["event"].wait(AI_REVIEW_S)
        if gate["decision"] == "hold":
            gate["event"].clear()
            gate["event"].wait(600)
        return gate["decision"] != "discard"
    finally:
        _AI_GATES.pop(fid, None)


def ai_gate(fid: str, decision: str) -> bool:
    g = _AI_GATES.get(fid)
    if not g or decision not in ("hold", "apply", "discard"):
        return False
    g["decision"] = decision
    g["event"].set()
    return True


def _part_sigs(store: "Store", n: Optional[int]) -> dict:
    """a version's parts as session 6's scope check reads them: {part: {"bbox": [dx, dy, dz], "cg": box centre}}"""
    if not n:
        return {}
    out = {}
    for p in (_read_json(store.vdir(n) / "geom.json", {}) or {}).get("parts") or []:
        try:
            lo, hi = p["bbox"]
            out[p["name"]] = {"bbox": [round(hi[i] - lo[i], 3) for i in range(3)],
                              "cg": [round((hi[i] + lo[i]) / 2, 3) for i in range(3)]}
        except (KeyError, TypeError, ValueError, IndexError):
            continue
    return out


def ai_edit(store: Store, builder: Builder, fid: str) -> None:
    """the bundle applied by the model, built, and repaired once if the build fails or the edit brought new findings.
    Uses Studio's fast annotation edit (studio.edit_from_annotation: the marked parts' code, the marked view, a
    SEARCH/REPLACE reply) when the harness has it, else EDIT_PROMPT_V2 with the instruction and the marked view."""
    import asyncio
    import contextlib
    b = store.feedback(fid)
    try:
        store.set_feedback(fid, status="taken", taken=_now(), by="llm")
        store.emit("feedback_taken", id=fid, by="llm")
        store.emit("say", text="Asking the model to apply it...", by="llm", id=fid)
        sys.path.insert(0, str(BACKEND / "occ_services"))
        with contextlib.redirect_stdout(sys.stderr):
            from occ_services import studio
            from occ_services.ai_prompts_v2 import BUILD123D_SYSTEM_PROMPT_V2, EDIT_PROMPT_V2
        prog = Path(store.program)
        code = prog.read_text()
        cur = store.state.get("current")
        summ = (store.version_info(cur).get("summary") or {}) if cur else {}
        before = list(summ.get("feedback") or [])
        measured = json.dumps({"parts": [p.get("name") for p in summ.get("parts") or []][:80],
                               "mass": (summ.get("mass") or {}).get("total_g"), "feedback": before[:10]}, default=str)
        label = f"AI edit: {b.get('text', '')[:60]}"
        t = time.time()
        state = None
        if hasattr(studio, "edit_from_annotation"):          # (session 6's fast path)
            r = asyncio.run(studio.edit_from_annotation(code, b, prompt="", measured=measured))
            new, note, state = (r.get("code") if r.get("ok") else None), r.get("summary") or "", r.get("state")
            mode = r.get("mode")
        else:
            text = EDIT_PROMPT_V2.format(prompt="", instruction=b["instruction"], measured=measured, code=code)
            content: Any = text
            marked = Path((b.get("images") or {}).get("marked") or "")
            if marked.is_file():
                content = [{"type": "text", "text": text},
                           {"type": "image", "source": {"type": "base64", "media_type": "image/png",
                                                        "data": studio._png_b64(marked)}}]
            reply = asyncio.run(studio._ask(studio._client(), BUILD123D_SYSTEM_PROMPT_V2, [{"role": "user", "content": content}]))
            new, spec, mode = studio.extract_code(reply), studio.extract_spec_text(reply), "full"
            note = (spec.splitlines()[0] if spec else "")
        if not new or new.strip() == code.strip():
            store.set_feedback(fid, status="error", error="the model returned no change")
            store.emit("feedback_done", id=fid, ok=False, note="The model returned no change.")
            return
        if not _review_diff(store, fid, code, new, note):       # (shown first: built after a short countdown)
            store.set_feedback(fid, status="cancelled", note="discarded before the build")
            store.emit("feedback_done", id=fid, ok=False, note="Discarded: the edit was not built.")
            return
        n = _apply_code(store, builder, new, label, fid)
        store.emit("say", text=f"Edited ({mode}, {time.time() - t:.0f} s): {note[:200].rstrip('.')}. Building v{n:04d}...", by="llm", id=fid)
        if state is not None and hasattr(studio, "continue_edit"):   # one repair round, in the same conversation
            m = _wait_version(store, n, "done")
            why = None
            if m.get("status") == "error":
                why = f"BUILD FAILED\n{m.get('error')}\n{(m.get('traceback') or '')[-2500:]}"
            elif m.get("status") == "done":
                after = (store.version_info(n).get("summary") or {}).get("feedback") or []
                intro = studio.new_findings(before, after) if hasattr(studio, "new_findings") else []
                if intro:
                    why = "The edited model built, but the edit introduced these problems:\n- " + "\n- ".join(intro)
                elif hasattr(studio, "scope_feedback"):   # (session 6: parts outside the marked ones changed)
                    try:
                        r = studio.scope_feedback(b, _part_sigs(store, cur), _part_sigs(store, n))
                        why = str(r) if r else None
                    except Exception:
                        why = None
            if why:
                store.emit("say", text="Repairing: " + why.splitlines()[0][:160], by="llm", id=fid)
                r2 = asyncio.run(studio.continue_edit(state, why))
                if r2.get("ok") and r2.get("code", "").strip() != new.strip():
                    n = _apply_code(store, builder, r2["code"], label + " (repaired)", fid)
                    note = r2.get("summary") or note
        store.set_feedback(fid, status="applied", applied_in=n, note=note[:300], llm_s=round(time.time() - t, 1))
        store.emit("feedback_done", id=fid, ok=True, v=n, note=note[:300] or f"applied in v{n:04d}", by="llm")
    except Exception as e:
        store.set_feedback(fid, status="error", error=f"{type(e).__name__}: {e}"[:400])
        store.emit("feedback_done", id=fid, ok=False, note=f"AI edit failed: {type(e).__name__}: {str(e)[:200]}")


_PREWARMED: Dict[str, float] = {}


def prewarm(code: str) -> None:
    """the system prompt + this program into the prompt cache when the person starts drawing (studio.prewarm_annotation,
    where the harness has it): a suggestion sent within the cache's life starts with both read from it"""
    import asyncio
    import contextlib
    h = code_hash(code)
    if not llm_available() or time.time() - _PREWARMED.get(h, 0) < 240:
        return
    _PREWARMED[h] = time.time()
    try:
        sys.path.insert(0, str(BACKEND / "occ_services"))
        with contextlib.redirect_stdout(sys.stderr):
            from occ_services import studio
        if hasattr(studio, "prewarm_annotation"):
            asyncio.run(studio.prewarm_annotation(code))
    except Exception:
        pass


# ---------------------------------------------------------------------------------------------------------------
# Parameters (Studio's extraction: top-level UPPER_CASE numbers)
# ---------------------------------------------------------------------------------------------------------------

_RANGE = re.compile(r"(-?\d+(?:\.\d+)?)\s*(?:\.\.|\u2013|to)\s*(-?\d+(?:\.\d+)?)")


def params_of(code: str, ranges: Optional[Dict[str, list]] = None) -> List[dict]:
    """the program's parameters (Studio's extraction) with a slider range each: the MOTION range when the parameter is
    swept (``ranges``), a range written in its comment ("(0..3)", "20 to 45"), else half to one and a half times the value"""
    if str(BACKEND / "occ_services") not in sys.path:
        sys.path.insert(0, str(BACKEND / "occ_services"))
    import contextlib
    with contextlib.redirect_stdout(sys.stderr):
        from occ_services.studio import extract_params
    out, seen = [], set()
    lines = code.splitlines()
    for p in extract_params(code):
        if p["name"] in seen:
            continue
        seen.add(p["name"])
        raw = lines[p["line"]]
        is_int = not re.search(r"[.eE]", raw.split("=", 1)[1].split("#", 1)[0])
        v = p["value"]
        # (half to one and a half times: a slider to 0 thickness or 0 height makes no design anyone wants)
        lo, hi = (0.5 * v, 1.5 * v) if v > 0 else (1.5 * v, 0.5 * v) if v < 0 else (0.0, 1.0)
        q = 10 ** math.floor(math.log10(hi - lo)) / 10           # (round ends: 560.5 .. 1681.5 -> 500 .. 1700)
        q = max(q, 1) if is_int else q
        lo, hi = math.floor(lo / q) * q, math.ceil(hi / q) * q
        lo, hi = (float(round(lo, 6)), float(round(hi, 6)))
        if is_int and 0 <= v <= 1 and ("FLAG" in p["name"] or "ON" in p["name"].split("_") or p["comment"].lower().startswith(("1 =", "0/1", "flag"))):
            lo, hi = 0, 1
        src = "default"
        m_ = _RANGE.search(p["comment"] or "")
        if m_ and float(m_.group(1)) < float(m_.group(2)) and float(m_.group(1)) <= v <= float(m_.group(2)):
            lo, hi, src = float(m_.group(1)), float(m_.group(2)), "comment"
        if ranges and p["name"] in ranges:
            lo, hi, src = float(min(ranges[p["name"]])), float(max(ranges[p["name"]])), "motion"
        out.append({**p, "int": is_int, "min": lo, "max": hi, "range_from": src,
                    "motion": src == "motion", "step": 1 if is_int else _nice_step(hi - lo)})
    return out


def _nice_step(span: float) -> float:
    import math
    if span <= 0:
        return 0.1
    e = 10 ** math.floor(math.log10(span / 200))
    return round(e, 6)


def apply_param_values(code: str, values: Dict[str, float]) -> str:
    import contextlib
    sys.path.insert(0, str(BACKEND / "occ_services"))
    with contextlib.redirect_stdout(sys.stderr):
        from occ_services.studio import apply_params
    return apply_params(code, values)


# ---------------------------------------------------------------------------------------------------------------
# The server
# ---------------------------------------------------------------------------------------------------------------

class MotionSweeper:
    """a version's MOTION parameter swept for the page's motion player: the program re-run at each value in a warm
    worker of its own (the version's code with the parameter's line rewritten; the program file is not touched),
    frames in versions/vNNNN/motion/<param>/fNN/, a motion_frame event as each one is done. A new sweep stops the
    one running; a sweep done before is served from disk."""

    def __init__(self, store: Store):
        self.store = store
        self.geom: Optional[GeomWorker] = None
        self.lock = threading.Lock()
        self.job: Optional[dict] = None

    def request(self, n: int, param: str, frames: int = 16) -> dict:
        st = self.store
        d = st.vdir(n)
        man = _read_json(d / "geom.json", {}) or {}
        mo = next((m for m in man.get("motion") or [] if m["param"] == param), None)
        if not mo:
            raise ValueError(f"v{n:04d} declares no MOTION for {param!r}")
        frames = max(2, min(60, int(frames)))
        lo, hi = mo["range"]
        values = [round(lo + (hi - lo) * k / (frames - 1), 6) for k in range(frames)]
        code = (d / "program.py").read_text()
        root = d / "motion" / re.sub(r"[^A-Za-z0-9_]+", "_", param)
        key = {"values": values, "hash": code_hash(code)}
        if _read_json(root / "sweep.json") == key and all((root / f"f{k:02d}" / "geom.json").exists() for k in range(frames)):
            for k, val in enumerate(values):            # (done before: the frames at once)
                st.emit("motion_frame", v=n, param=param, k=k, value=val, n_frames=frames,
                        dir=f"versions/{d.name}/motion/{root.name}/f{k:02d}")
            st.emit("motion_done", v=n, param=param, n_frames=frames, cached=True)
            return {"ok": True, "frames": frames, "cached": True}
        codes = []
        for val in values:
            c = apply_param_values(code, {param: val})
            if c == code and abs(val - (mo.get("value") or 0)) > 1e-9:
                raise ValueError(f"{param} is not a top-level number in the program: it cannot be swept here")
            codes.append(c)
        with self.lock:                                 # (the old sweep stops before its folder is cleared)
            old = self.job
            if old:
                old["cancelled"] = True
                if self.geom:
                    self.geom.cancel()
        if old and old.get("thread"):
            old["thread"].join(30)
        if root.exists():
            shutil.rmtree(root, ignore_errors=True)
        root.mkdir(parents=True)
        _atomic_write(root / "sweep.json", json.dumps(key))
        job = {"n": n, "param": param, "cancelled": False}
        with self.lock:
            if self.job:
                self.job["cancelled"] = True
                if self.geom:
                    self.geom.cancel()
            self.job = job
        job["thread"] = threading.Thread(target=self._run, args=(job, codes, values, root), daemon=True)
        job["thread"].start()
        return {"ok": True, "frames": frames}

    def _run(self, job, codes, values, root):
        st, n, param = self.store, job["n"], job["param"]
        with self.lock:
            if self.geom is None:
                self.geom = GeomWorker()
        frames = [{"code": c, "out_dir": str(root / f"f{k:02d}")} for k, c in enumerate(codes)]
        seen = set()
        done = threading.Event()

        def watch():                                    # (each frame's geom.json, as the worker writes it)
            while not done.is_set() or len(seen) < len(frames):
                for k, f in enumerate(frames):
                    if k in seen:
                        continue
                    g = Path(f["out_dir"]) / "geom.json"
                    if g.exists():
                        seen.add(k)
                        info = _read_json(g, {}) or {}
                        if not job["cancelled"]:
                            st.emit("motion_frame", v=n, param=param, k=k, value=values[k], n_frames=len(frames),
                                    dir=str(Path(f["out_dir"]).relative_to(st.out)), error=info.get("error"))
                if done.is_set():
                    break
                time.sleep(0.15)
        w = threading.Thread(target=watch, daemon=True)
        w.start()
        t = time.time()
        rep = self.geom.run({"frames": frames, "deflection": 0.05, "mem_gb": float(os.getenv("STUDIO_QUICK_MEM_GB", "4")),
                             "cpu_s": int(os.getenv("STUDIO_BUILD_TIMEOUT", "240")) * 2}, lambda: job["cancelled"])
        done.set()
        w.join()
        if not job["cancelled"]:
            st.emit("motion_done", v=n, param=param, n_frames=len(frames), ok=bool(rep.get("ok")),
                    error=rep.get("error"), seconds=round(time.time() - t, 1))

    def cancel(self):
        with self.lock:
            if self.job:
                self.job["cancelled"] = True
            if self.geom:
                self.geom.cancel()

    def close(self):
        self.cancel()
        if self.geom:
            self.geom.close()


class LookRenderer:
    """a studio-look image of a version from the page's camera direction, on request (session 3's previewer: the
    final render's materials and lights at a preview's size), in a worker of its own closed after; one at a time,
    the newest request wins. versions/vNNNN/look_NN.png, a ``look`` event (``look_failed`` if it could not)."""

    def __init__(self, store: Store):
        self.store = store
        self.job: Optional[dict] = None
        self.lock = threading.Lock()

    def request(self, n: int, direction, aspect: float = 1.33, fov: float = 26.0, hide=()) -> dict:
        d = self.store.vdir(n)
        if not (d / "program.py").exists():
            raise ValueError(f"no version {n}")
        dv = [float(x) for x in direction][:3]
        if len(dv) != 3 or not any(abs(x) > 1e-9 for x in dv):
            raise ValueError("direction: three numbers, not all zero")
        k = len(list(d.glob("look_*.png"))) + 1
        out = d / f"look_{k:02d}.png"
        job = {"n": n, "cancelled": False, "worker": None}
        with self.lock:
            old, self.job = self.job, job
        if old:
            self._cancel(old)
        look = {"dir": dv, "out": str(out), "size": int(os.getenv("STUDIO_VIEW_LOOK_PX", "768")),
                "aspect": max(0.5, min(2.5, float(aspect))), "fov": max(10.0, min(70.0, float(fov))),
                "hide": [str(h) for h in hide][:200]}
        threading.Thread(target=self._run, args=(job, (d / "program.py").read_text(), look), daemon=True).start()
        self.store.emit("look_started", v=n, k=k)
        return {"ok": True, "k": k}

    def _run(self, job, code, look):
        if job["cancelled"]:
            return
        w = job["worker"] = GeomWorker()
        try:
            rep = w.run({"code": code, "look": look, "mem_gb": float(os.getenv("STUDIO_QUICK_MEM_GB", "4")),
                         "cpu_s": int(os.getenv("STUDIO_BUILD_TIMEOUT", "240"))}, lambda: job["cancelled"])
        finally:
            w.close()
        if job["cancelled"]:
            return
        if not rep.get("ok") or not Path(look["out"]).exists():
            self.store.emit("look_failed", v=job["n"], error=str(rep.get("error") or "no image")[:300])
            return
        rel = f"versions/{self.store.vdir(job['n']).name}/{Path(look['out']).name}"
        self.store.emit("look", v=job["n"], img=rel, seconds=rep.get("seconds"), dir=look["dir"])

    def _cancel(self, j):
        j["cancelled"] = True
        if j.get("worker"):
            j["worker"].cancel()
            j["worker"].close()

    def cancel(self):
        if self.job:
            self._cancel(self.job)


class ParamProber:
    """after a version builds (and nothing else runs), which parts each parameter moves: each nudged ~4 % and the
    program re-run in the motion sweeper's warm worker (versions/vNNNN/param_parts.json, a param_parts event). Only
    for programs that run in a few seconds; a new build stops it."""

    def __init__(self, store: Store, sweeper: "MotionSweeper", builder: Builder):
        self.store, self.sweeper, self.builder = store, sweeper, builder
        self.job: Optional[dict] = None

    def maybe(self, n: int) -> None:
        d = self.store.vdir(n)
        if (d / "param_parts.json").exists() or os.getenv("STUDIO_VIEW_PROBE", "1") == "0":
            return
        geom = _read_json(d / "geom.json", {}) or {}
        prog_s = (geom.get("seconds") or {}).get("program", 99)
        if prog_s > float(os.getenv("STUDIO_VIEW_PROBE_MAX_S", "12")):
            return                                      # (a slow program: the probe would cost minutes)
        code = (d / "program.py").read_text()
        probes = []
        for p in params_of(code)[:60]:
            v = p["value"]
            nv = (v + (1 if v >= 0 else -1)) if p["int"] else (v * 1.04 if abs(v) > 1e-9 else 0.5)
            c = apply_param_values(code, {p["name"]: nv})
            if c != code:
                probes.append({"name": p["name"], "code": c, "d": nv - v})
        if not probes:
            return
        job = {"n": n, "cancelled": False, "budget_s": max(60.0, min(300.0, 30.0 * float(prog_s)))}   # (the arm: ~3.5 min)
        self.job = job
        threading.Thread(target=self._run, args=(job, code, probes), daemon=True).start()

    def _run(self, job, code, probes):
        if job["cancelled"]:                            # (a new build came first)
            return
        w = job["worker"] = GeomWorker()                # (its own worker, closed after: no memory kept idle)
        try:
            rep = w.run({"code": code, "probes": probes, "budget_s": job["budget_s"], "mem_gb": float(os.getenv("STUDIO_QUICK_MEM_GB", "4")),
                         "cpu_s": int(os.getenv("STUDIO_BUILD_TIMEOUT", "240"))}, lambda: job["cancelled"])
        finally:
            w.close()
        if job["cancelled"] or not rep.get("ok"):
            return
        out = {"moves": rep["moves"], "skipped": rep.get("skipped") or [], "seconds": rep.get("seconds"),
               "base": rep.get("base") or {}, "boxes": rep.get("boxes") or {},
               "d": {p["name"]: p["d"] for p in probes}}
        _atomic_write(self.store.vdir(job["n"]) / "param_parts.json", json.dumps(out, indent=1))
        self.store.emit("param_parts", v=job["n"], **out)

    def cancel(self):
        j = self.job
        if j and not j["cancelled"]:
            j["cancelled"] = True
            if j.get("worker"):
                j["worker"].cancel()
                j["worker"].close()


# ---------------------------------------------------------------------------------------------------------------
# The chat panel: each message runs Claude Code headless (`claude -p`) in the repo, one session resumed throughout,
# so typing in the page is typing in a terminal session. It edits the program; the viewer rebuilds on save.
# ---------------------------------------------------------------------------------------------------------------

# (a Bash rule's prefix ends at a word: "-m cad_bench:*" never matched "-m cad_bench.studio_view wait", so each tool is named)
_CHAT_MODULES = ("studio_view", "agent_build", "edit_bench", "quality_bench", "surface_quality", "selftest", "doctor")
CHAT_TOOLS = ["Read", "Grep", "Glob", "Edit", "Write", "Bash(ls:*)", "Bash(git diff:*)", "Bash(git status:*)",
              *[f"Bash({py} -m cad_bench.{m}:*)" for m in _CHAT_MODULES
                for py in ("python", ".venv/bin/python", "venv/bin/python", sys.executable)]]


def _tool_status(c: dict) -> str:
    """what a tool call is doing, in words, for the live status line"""
    i, n = c.get("input") or {}, c.get("name", "")
    f = Path(i.get("file_path") or i.get("path") or "").name
    cmd = str(i.get("command") or "")
    if n == "Bash" and ("agent_build" in cmd or "studio_view wait" in cmd):
        return "Building and checking the design"
    return {"Read": f"Reading {f}", "Edit": f"Editing {f}", "Write": f"Writing {f}", "Grep": f"Searching for {i.get('pattern', '')}",
            "Glob": f"Looking for {i.get('pattern', '')}", "Bash": f"Running {cmd[:60]}"}.get(n, f"Using {n}")[:90]


def _tool_line(c: dict) -> str:
    """a tool call in one line, for the thread: 'Edit cycloidal_actuator.py', 'Bash: python -m ...'"""
    i = c.get("input") or {}
    arg = i.get("file_path") or i.get("path") or i.get("pattern") or i.get("command") or i.get("description") or ""
    if i.get("file_path") or i.get("path"):
        arg = Path(arg).name
    return f"{c.get('name', '?')} {str(arg)[:140]}".strip()


class Chat:
    def __init__(self, store: Store):
        self.store = store
        self.path = store.view / "chat.json"
        self.cwd = Path(__file__).resolve().parents[1]           # (the repository root: where the venv and the projects live)
        self.proc: Optional[subprocess.Popen] = None
        self.lock = threading.Lock()

    def log(self) -> dict:
        return _read_json(self.path, None) or {"session": None, "messages": []}

    def busy(self) -> bool:
        return bool(self.proc and self.proc.poll() is None) or bool(self.log().get("waiting"))

    def agent_listening(self) -> bool:
        """a Claude Code session in a terminal is waiting on the queue (``next --wait``), or answering one of ours"""
        hb = self.store.view / "agent_listening"
        if hb.exists() and time.time() - hb.stat().st_mtime < 15:
            return True
        w = self.log().get("waiting")
        return bool(w and self.store.feedback(w).get("status") == "taken")

    def to_agent(self, text: str, bundle: Optional[dict]) -> None:
        """the message goes to the terminal session's queue; its `say` / `done` replies land in the thread"""
        b = bundle or self.store.save_feedback({"text": text, "apply": "agent"})
        self.store.set_feedback(b["id"], apply="agent", chat=True, status="pending")
        self._add("user", text, fid=b["id"], **({"parts": [p["name"] for p in b["parts"]][:8]} if bundle else {}))
        with self.store.lock:
            d = self.log()
            d["waiting"] = b["id"]
            _atomic_write(self.path, json.dumps(d, indent=1))
        self.store.emit("chat_busy", busy=True)

    def reply(self, text: str, finished: bool = True) -> None:
        """the terminal session's answer (``say`` / ``done``)"""
        if text:
            self._add("assistant", text)
        if finished and self.log().get("waiting"):
            with self.store.lock:
                d = self.log()
                d["waiting"] = None
                _atomic_write(self.path, json.dumps(d, indent=1))
            self.store.emit("chat_busy", busy=False)

    def _add(self, role: str, text: str, **kw) -> None:
        with self.store.lock:
            d = self.log()
            d["messages"].append({"role": role, "text": text, "t": _now(), **kw})
            _atomic_write(self.path, json.dumps(d, indent=1))
            i = len(d["messages"]) - 1
        self.store.emit("chat", i=i, role=role, text=text[:20000], **kw)

    def _prompt(self, text: str, bundle: Optional[dict]) -> str:
        st = self.store
        cur = st.state.get("current")
        head = []
        if not self.log().get("session"):                       # (the first message of the session: the setting)
            head = [f"You are answering in the chat panel of the Prometheus studio viewer (the browser 3D view of the CAD "
                    f"harness; the person sees the model there, not this terminal). Design program: {st.program}. Viewer "
                    f"folder: {st.out}. The viewer rebuilds the program whenever the file is saved: to change the design, "
                    f"edit that file, then run `{sys.executable} -m cad_bench.studio_view wait {st.out}` for the build's "
                    f"verdict. AGENTS.md explains the harness if you need it. Answer as you would in a terminal: "
                    f"short and plain (markdown is rendered). Never commit or push.", ""]
        head.append(f"(Viewer on v{int(cur):04d}.)" if isinstance(cur, int) else "")
        if bundle:
            head.append(bundle["instruction"])
        return "\n".join([*head, "", text]).strip()

    def send(self, text: str, bundle: Optional[dict] = None) -> bool:
        with self.lock:
            if self.busy():
                return False
            exe = shutil.which("claude")
            if not exe:
                self._add("error", "The `claude` command is not on this machine's PATH: install Claude Code to use the chat.")
                return True
            prompt = self._prompt(text, bundle)                  # (before _add: the session is read from the log)
            self._add("user", text, **({"fid": bundle["id"], "parts": [p["name"] for p in bundle["parts"]][:8]} if bundle else {}))
            args = [exe, "-p", prompt, "--output-format", "stream-json", "--verbose", "--include-partial-messages",
                    "--permission-mode", "acceptEdits",
                    "--allowedTools", *CHAT_TOOLS]
            if self.log().get("session"):
                args += ["--resume", self.log()["session"]]
            env = {k: v for k, v in os.environ.items() if k != "ANTHROPIC_API_KEY"}   # (the person's own Claude login)
            self.proc = subprocess.Popen(args, cwd=str(self.cwd), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                         stderr=subprocess.PIPE, text=True, env=env, start_new_session=True)
            self.store.emit("chat_busy", busy=True)
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
        return True

    def _read(self, p: subprocess.Popen) -> None:
        sid, said, result = None, False, None
        buf, last = "", 0.0
        self.store.emit("chat_status", text="Thinking")
        for ln in p.stdout:
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get("type") == "system" and e.get("subtype") == "init":
                sid = e.get("session_id")
                with self.store.lock:                            # (kept at once: a stop mid-reply still resumes)
                    d = self.log()
                    d["session"] = sid
                    _atomic_write(self.path, json.dumps(d, indent=1))
            elif e.get("type") == "stream_event":            # (token by token: the live reply and what it is doing)
                ev = e.get("event") or {}
                if ev.get("type") == "content_block_start":
                    kind = (ev.get("content_block") or {}).get("type")
                    if kind == "thinking":
                        self.store.emit("chat_status", text="Thinking")
                    elif kind == "tool_use":
                        self.store.emit("chat_status", text=f"Using {(ev.get('content_block') or {}).get('name', 'a tool')}")
                    elif kind == "text":
                        self.store.emit("chat_status", text="Writing")
                elif ev.get("type") == "content_block_delta" and (ev.get("delta") or {}).get("type") == "text_delta":
                    buf += ev["delta"].get("text", "")
                    if time.time() - last > 0.05:            # (deltas batched: ~20 updates a second)
                        self.store.emit("chat_delta", text=buf)
                        buf, last = "", time.time()
                elif ev.get("type") == "content_block_stop" and buf:
                    self.store.emit("chat_delta", text=buf)
                    buf = ""
            elif e.get("type") == "assistant":
                for c in (e.get("message") or {}).get("content") or []:
                    if c.get("type") == "text" and c.get("text", "").strip():
                        buf = ""                                 # (the whole text is here: no late delta after it)
                        self._add("assistant", c["text"].strip())
                        said = True
                    elif c.get("type") == "tool_use":
                        self._add("tool", _tool_line(c))
                        self.store.emit("chat_status", text=_tool_status(c))
            elif e.get("type") == "result":
                result = e
        p.wait()
        err = (p.stderr.read() or "").strip()[-600:]
        if p.returncode not in (0, -signal.SIGTERM, -signal.SIGKILL) and not said:
            self._add("error", f"Claude Code exited ({p.returncode}): {err or (result or {}).get('result') or 'no output'}")
        elif result and result.get("is_error") and not said:
            self._add("error", str(result.get("result") or "failed"))
        self.store.emit("chat_busy", busy=False)

    def stop(self) -> None:
        if self.proc and self.proc.poll() is None:
            _kill_tree(self.proc)
            self._add("error", "Stopped.")
        elif self.log().get("waiting"):
            self.reply("", True)

    def clear(self) -> None:
        self.stop()
        with self.store.lock:
            _atomic_write(self.path, json.dumps({"session": None, "messages": []}))
        self.store.emit("chat_clear")


class Viewer:
    def __init__(self, program: Optional[str], out: str, full=False, watch=True, renders=True, checks=True,
                 build_first=True):
        self.store = Store(out, program)
        self.token = secrets.token_urlsafe(18)
        try:                                             # (this user's own tools, e.g. agent_build's preview, read it;
            tf = Path(out) / "view" / "token"            #  the page gets it in its HTML)
            tf.parent.mkdir(parents=True, exist_ok=True)
            tf.write_text(self.token)
            os.chmod(tf, 0o600)
        except OSError:
            pass
        self.builder = Builder(self.store, full=full, renders=renders, checks=checks)
        self.motion = MotionSweeper(self.store)
        self.prober = ParamProber(self.store, self.motion, self.builder)
        self.looks = LookRenderer(self.store)
        self.chat = Chat(self.store)
        self.builder.on_done = lambda n: self.prober.maybe(n)
        self.builder.on_request = lambda: self.prober.cancel()
        self.watch = watch and bool(self.store.program)
        self.closed = False
        self.streams = 0                                 # pages connected now (their event streams)
        self.last_active = time.time()                   # the last request, page or build (idle_s)
        self._mtime = None
        self._dep_mtimes: Dict[str, Optional[float]] = {}   # (the watcher's: the helpers and designs the program reads)
        self._wlock = threading.Lock()
        for k in self.store.version_numbers():          # (a viewer stopped mid-build left these unfinished)
            if self.store.meta(k).get("status") in ("queued", "geometry", "checks", "renders"):
                self.store.update_meta(k, status="interrupted")
        prog = Path(self.store.program) if self.store.program else None
        if prog and prog.exists():
            self._mtime = prog.stat().st_mtime
            cur = self.store.state.get("current")
            latest = self.store.version_numbers()
            same = bool(latest) and self.store.meta(latest[-1]).get("hash") == code_hash(prog.read_text()) \
                and self.store.meta(latest[-1]).get("status") == "done" \
                and self.store.meta(latest[-1]).get("harness") == harness_stamp()   # (a harness change: a catalogue model...)
            if build_first and not same:
                self.builder.request(prog.read_text(), "start", "first build")
            elif same and cur is None:
                self.store.set_current(latest[-1])
        self.store.emit("hello", program=self.store.program, watch=self.watch)
        if self.watch:
            threading.Thread(target=self._watch, daemon=True).start()

    def _deps(self) -> dict:
        """the helper modules the newest built version imported (geom.json "deps"): {path: mtime}"""
        for n in reversed(self.store.version_numbers()):
            g = _read_json(self.store.vdir(n) / "geom.json")
            if g is not None:
                out = {}
                for f in g.get("deps") or []:
                    try:
                        out[f] = Path(f).stat().st_mtime
                    except OSError:
                        out[f] = None
                return out
        return {}

    def _sc_note(self, files) -> str:
        """What changed in SolidCraft designs since the last version built from them: parameters and timeline
        features, as ``scraft.describe_diff`` says it (the version's note, and the agent's ``next``)."""
        snaps = getattr(self, "_sc_snaps", None)
        if snaps is None:
            snaps = self._sc_snaps = {}
        lines = []
        for f in files:
            try:
                now = Path(f).read_bytes()
            except OSError:
                continue
            old = snaps.get(f)
            snaps[f] = now
            if old is None:
                continue
            try:
                import tempfile
                sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "occ_services"))
                import scraft
                with tempfile.NamedTemporaryFile(suffix=".sc", delete=False) as t:
                    t.write(old)
                try:
                    txt = scraft.describe_diff(scraft.diff(t.name, f, measure=False))
                finally:
                    os.unlink(t.name)
                lines.append(f"{Path(f).name} (SolidCraft): " + "; ".join(txt.splitlines()[:8]))
            except Exception as e:                       # the rebuild still happens
                lines.append(f"{Path(f).name} changed ({e.__class__.__name__})")
        return " | ".join(lines)

    def _snap_sc(self, deps):
        snaps = getattr(self, "_sc_snaps", None)
        if snaps is None:
            snaps = self._sc_snaps = {}
        for f in deps:
            if f.endswith(".sc") and f not in snaps:
                try:
                    snaps[f] = Path(f).read_bytes()
                except OSError:
                    pass

    def _design_paths(self) -> List[str]:
        """the SolidCraft designs the program reads: the watcher's, else the newest version's"""
        scs = [f for f in self._dep_mtimes if f.endswith(".sc")]
        if not scs:
            for n in reversed(self.store.version_numbers()[-3:]):
                ds = self.store.meta(n).get("designs")
                if ds:
                    return list(ds.values())
        return scs

    def _designs_now(self) -> Dict[str, bytes]:
        """those designs as they are on disk: the next version's snapshot"""
        return read_designs(self._design_paths())

    def restore_designs(self, k: int) -> List[str]:
        """version k's SolidCraft designs written back where the program reads them (where the file differs): the
        paths put back. The watcher learns of the write here, so a restore is one build, not two."""
        put = []
        with self._wlock:
            for p, snap in self.store.design_snapshots(k).items():
                b = snap.read_bytes()
                try:
                    if Path(p).read_bytes() == b:
                        continue
                except OSError:
                    pass
                tmp = Path(p).with_name(Path(p).name + f".restore{os.getpid()}")
                tmp.write_bytes(b)
                tmp.replace(p)
                if p in self._dep_mtimes:
                    self._dep_mtimes[p] = Path(p).stat().st_mtime
                snaps = getattr(self, "_sc_snaps", None)
                if snaps is not None:
                    snaps[p] = b
                put.append(p)
        return put

    def _watch(self):
        prog = Path(self.store.program)
        deps_from = None
        while not self.closed:
            time.sleep(0.3)
            latest = (self.store.version_numbers() or [None])[-1]
            key = (latest, latest is not None and (self.store.vdir(latest) / "geom.json").exists())
            if key != deps_from:                        # (a new version built: the helpers it imported, as they are now)
                with self._wlock:
                    deps_from, self._dep_mtimes = key, self._deps()
                    self._snap_sc(self._dep_mtimes)
            changed = []
            with self._wlock:
                deps = self._dep_mtimes
                for f, m0 in deps.items():              # (a helper module edited: the program rebuilt, same text)
                    try:
                        m = Path(f).stat().st_mtime
                    except OSError:
                        m = None
                    if m != m0:
                        deps[f] = m
                        changed.append(Path(f).name)
            if changed:
                time.sleep(0.15)
                note = f"{', '.join(changed[:3])} changed"
                sc = [f for f in deps if f.endswith(".sc") and Path(f).name in changed]
                if sc:                                  # a SolidCraft design saved (in the app, or by the agent):
                    note = self._sc_note(sc) or note    # say what changed in it, as the person did it
                try:
                    import scraft                       # a bare .sc's program: written again (new parameters, an
                    new = scraft.regenerate(prog)       # edited <design>.harness.py)
                    if new is not None:
                        self._mtime = prog.stat().st_mtime
                except Exception:
                    pass
                try:
                    self.builder.request(prog.read_text(), "saved", note, force=True, designs=self._designs_now())
                except OSError:
                    pass
                continue
            try:
                mt = prog.stat().st_mtime
            except OSError:
                continue
            if mt == self._mtime:
                continue
            self._mtime = mt
            time.sleep(0.15)                            # (an editor's write in two steps: read once it settles)
            try:
                code = prog.read_text()
            except OSError:
                continue
            if code.strip() and code_hash(code) != self.builder.last_hash:
                self.builder.request(code, "saved", "the program file changed", designs=self._designs_now())

    def state(self) -> dict:
        st = self.store
        code = ""
        if st.program and Path(st.program).exists():
            code = Path(st.program).read_text()
        fbs = [{k: b.get(k) for k in ("id", "created", "status", "text", "version", "applied_in", "note", "apply", "error")}
               | {"parts": [p["name"] for p in b.get("parts") or []][:8]}
               for b in (st.feedback(f) for f in st.feedback_ids()[-60:]) if b.get("apply") != "chat"]
        try:
            cur = st.state.get("current")
            mo = ((_read_json(st.vdir(cur) / "geom.json", {}) or {}).get("motion") or []) if cur else []
            params = params_of(code, {m["param"]: m["range"] for m in mo}) if code else []
        except Exception:
            params = []
        return {"program": st.program, "program_name": Path(st.program).name if st.program else None,
                "title": display_name(st.source),
                "out": str(st.out), "current": st.state.get("current"), "versions": st.versions(),
                "params": params, "busy": self.builder.busy(), "feedback": fbs, "llm": llm_available(),
                "chat": {"messages": self.chat.log()["messages"], "busy": self.chat.busy(),
                         "terminal": self.chat.agent_listening(),
                         "available": bool(shutil.which("claude"))},
                "watch": self.watch, "tier": "full" if self.builder.full else "quick", "hash": code_hash(code) if code else None,
                "design_hash": design_hash(self._designs_now()),
                "checks": self.builder.checks, "renders": self.builder.renders, "pid": os.getpid(),
                "events_pos": st.events.stat().st_size if st.events.exists() else 0}

    def idle_s(self) -> float:
        """seconds with no page connected, no request and no build running (0 while any of them is)"""
        if self.streams > 0 or self.builder.busy() or self.chat.busy():
            self.last_active = time.time()
            return 0.0
        return time.time() - self.last_active

    def close(self):
        self.closed = True
        self.prober.cancel()
        self.looks.cancel()
        self.builder.close()
        self.motion.close()
        self.chat.stop()


def make_handler(v: Viewer):
    st = v.store
    page = (ASSETS / "index.html")

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _send(self, code, body: bytes, ctype="application/json", extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            for k, val in (extra or {}).items():
                self.send_header(k, val)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, d, code=200):
            self._send(code, json.dumps(d, default=str).encode())

        def _host_ok(self) -> bool:                    # (DNS rebinding: only our own address)
            h = (self.headers.get("Host") or "").split(":")[0]
            return h in ("127.0.0.1", "localhost", "[::1]", "")

        def do_GET(self):
            if not self._host_ok():
                return self._send(403, b"forbidden", "text/plain")
            v.last_active = time.time()
            from urllib.parse import parse_qs, unquote, urlsplit
            u = urlsplit(self.path)
            path, q = u.path, parse_qs(u.query)
            try:
                if path in ("/", "/index.html"):
                    html = page.read_text().replace("__STUDIO_TOKEN__", v.token)
                    return self._send(200, html.encode(), CTYPES[".html"])
                if path.startswith("/assets/"):
                    f = (ASSETS / unquote(path[len("/assets/"):])).resolve()
                    if ASSETS.resolve() not in f.parents or not f.is_file():
                        return self._send(404, b"not found", "text/plain")
                    return self._send(200, f.read_bytes(), CTYPES.get(f.suffix, "application/octet-stream"),
                                      {"Cache-Control": "max-age=3600"} if "/vendor/" in path else None)
                if path == "/gallery":                    # (every design: the logo opens it)
                    return self._send(200, gallery_html(v.token).encode(), CTYPES[".html"])
                if path == "/rthumb":
                    b = recent_thumb((q.get("out") or [""])[0])
                    if b:
                        return self._send(200, b, "image/jpeg" if b[:2] == b"\xff\xd8" else "image/png")
                if path.startswith("/thumb/"):
                    b = gallery_thumb(unquote(path[len("/thumb/"):]))
                    return self._send(200, b, "image/jpeg" if b[:2] == b"\xff\xd8" else "image/png", {"Cache-Control": "max-age=86400"}) \
                        if b else self._send(404, b"not found", "text/plain")
                if path == "/api/state":
                    return self._json(v.state())
                if path.startswith("/api/version/"):
                    info = st.version_info(int(path.rsplit("/", 1)[1]))
                    return self._json(info if info else {"error": "no such version"}, 200 if info else 404)
                if path == "/api/events":
                    return self._json(st.read_events(int((q.get("since") or ["0"])[0] or 0)))
                if path == "/api/stream":                 # (a reconnect resumes at Last-Event-ID)
                    since = self.headers.get("Last-Event-ID") or (q.get("since") or ["0"])[0] or 0
                    return self._stream(int(since))
                if path.startswith("/api/feedback/"):
                    b = st.feedback(path.rsplit("/", 1)[1])
                    return self._json(b if b else {"error": "no such feedback"}, 200 if b else 404)
                if path == "/api/recent":                 # (the switcher: the designs viewers were opened on)
                    return self._json({"recent": recent(st.out)})
                if path == "/api/diff":                   # (?v=N: its code against the version before it, or ?a=&b=)
                    import difflib
                    b_ = int((q.get("v") or q.get("b") or ["0"])[0])
                    nums = [k for k in st.version_numbers() if k < b_]
                    a_ = int((q.get("a") or [str(nums[-1] if nums else 0)])[0])
                    fa, fb = st.vdir(a_) / "program.py", st.vdir(b_) / "program.py"
                    ta = fa.read_text().splitlines() if a_ and fa.is_file() else []
                    tb = fb.read_text().splitlines() if fb.is_file() else []
                    d = list(difflib.unified_diff(ta, tb, f"v{a_:04d}", f"v{b_:04d}", n=2, lineterm=""))
                    dd = _design_diff(st, a_, b_)         # (a SolidCraft design: what changed in it, in words)
                    return self._json({"a": a_, "b": b_, "diff": "\n".join(d[:4000]),
                                       "added": sum(1 for x in d if x.startswith("+") and not x.startswith("+++")),
                                       "removed": sum(1 for x in d if x.startswith("-") and not x.startswith("---")),
                                       **({"design_diff": dd} if dd else {})})
                if path == "/api/code":
                    n = int((q.get("v") or ["0"])[0] or 0)
                    f = st.vdir(n) / "program.py" if n else Path(st.program or "")
                    return self._send(200, f.read_bytes() if f.is_file() else b"", CTYPES[".py"])
                if path.startswith("/files/"):
                    f = (st.out / unquote(path[len("/files/"):])).resolve()
                    gz = f.with_name(f.name + ".gz")
                    if st.out in f.parents and not f.is_file() and gz.is_file():   # (a STEP the tidy gzipped)
                        return self._send(200, gz.read_bytes(), CTYPES.get(f.suffix, "application/octet-stream"),
                                          {"Content-Encoding": "gzip"})
                    if st.out not in f.parents or not f.is_file():
                        return self._send(404, b"not found", "text/plain")
                    rng = re.fullmatch(r"bytes=(\d+)-(\d*)", self.headers.get("Range") or "")
                    if rng and f.suffix == ".mp4":           # (Safari plays a video only from byte ranges)
                        data = f.read_bytes()
                        a = int(rng.group(1))
                        b = min(int(rng.group(2) or len(data) - 1), len(data) - 1)
                        return self._send(206, data[a:b + 1], CTYPES[".mp4"],
                                          {"Content-Range": f"bytes {a}-{b}/{len(data)}", "Accept-Ranges": "bytes"})
                    immut = "/versions/" in path and f.suffix in (".glb", ".png")
                    return self._send(200, f.read_bytes(), CTYPES.get(f.suffix, "application/octet-stream"),
                                      {"Cache-Control": "max-age=86400"} if immut else None)
                if re.fullmatch(r"/[a-z0-9-]+/?", path):     # (/leader-arm: the design's own address, the same page)
                    html = page.read_text().replace("__STUDIO_TOKEN__", v.token)
                    return self._send(200, html.encode(), CTYPES[".html"])
                return self._send(404, b"not found", "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                try:
                    return self._json({"error": f"{type(e).__name__}: {e}"}, 500)
                except Exception:
                    pass

        def _stream(self, since: int):
            """server-sent events: the event file tailed; a comment line every 10 s keeps the connection open"""
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            pos, last = since, time.time()
            self.close_connection = True
            v.streams += 1
            try:
                while not v.closed:
                    r = st.read_events(pos, 500)
                    if r["events"]:
                        pos = r["next"]
                        payload = "".join(f"data: {json.dumps(e, default=str)}\nid: {end}\n\n" for e, end in zip(r["events"], r["ends"]))
                        self.wfile.write(payload.encode())
                        self.wfile.flush()
                        last = time.time()
                    elif time.time() - last > 10:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
                        last = time.time()
                    time.sleep(0.12)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                v.streams -= 1
                v.last_active = time.time()

        def do_POST(self):
            if not self._host_ok() or self.headers.get("X-Studio-Token") != v.token:
                return self._send(403, b'{"ok": false, "error": "forbidden"}')
            v.last_active = time.time()
            path = self.path.split("?")[0]
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
                if path == "/api/params":
                    prog = Path(st.program)
                    new = apply_param_values(prog.read_text(), {k: float(x) for k, x in (body.get("values") or {}).items()})
                    vals = ", ".join(f"{k} = {x:g}" for k, x in (body.get("values") or {}).items())
                    num = v.builder.request(new, "params", vals[:120])
                    prog.write_text(new)
                    v._mtime = prog.stat().st_mtime
                    return self._json({"ok": True, "v": num})
                if path == "/api/build":
                    prog = Path(st.program)
                    num = v.builder.request(prog.read_text(), "rebuild", "rebuilt from the page", force=True)
                    return self._json({"ok": True, "v": num})
                if path == "/api/preview":                # (an agent_build round starting: its geometry shown at once)
                    prog = Path(st.program)
                    num = v.builder.request(prog.read_text(), "agent_build", "agent_build round", force=True,
                                            geometry_only=True)
                    return self._json({"ok": True, "v": num})
                if path == "/api/stop":                   # (the person stops the running build / agent round)
                    r = v.builder.running
                    v.builder._cancel_running()
                    if r:
                        st.update_meta(r["n"], status="interrupted")
                    (Path(st.out) / "stop.request").write_text(str(time.time()))   # (an agent_build round polls it)
                    st.emit("say", text="Stopped by you: say what to change and send it.", by="viewer")
                    st.emit("stage", v=None, stage="stopped", message="Stopped")
                    return self._json({"ok": True})
                if path == "/api/thumb":               # ({v, png}: the page's picture of a version, for the Recent card)
                    k, png = int(body["v"]), str(body.get("png") or "")
                    if not png.startswith("data:image/jpeg;base64,") or len(png) > 2_000_000 or not st.vdir(k).is_dir():
                        return self._json({"ok": False}, 400)
                    import base64
                    tmp = st.vdir(k) / f"view.jpg.tmp{os.getpid()}"
                    tmp.write_bytes(base64.b64decode(png.split(",", 1)[1]))
                    os.replace(tmp, st.vdir(k) / "view.jpg")
                    return self._json({"ok": True})
                if path == "/api/restore":
                    k = int(body["v"])
                    code = (st.vdir(k) / "program.py").read_text()
                    prog = Path(st.program)
                    put = v.restore_designs(k)           # (a SolidCraft design as it was in that version, too)
                    label = f"restored v{k:04d}" + (f" ({', '.join(Path(p).name for p in put)} as it was)" if put else "")
                    num = v.builder.request(code, "restore", label, restored=k, parent=k, force=bool(put),
                                            designs=v._designs_now())
                    prog.write_text(code)
                    v._mtime = prog.stat().st_mtime
                    return self._json({"ok": True, "v": num, "designs": [Path(p).name for p in put]})
                if path == "/api/feedback":
                    b = st.save_feedback(body)
                    if b["apply"] == "ai":
                        if not llm_available():
                            st.set_feedback(b["id"], apply="agent")
                            st.emit("say", text="No ANTHROPIC_API_KEY here: the feedback waits for the agent.")
                        else:
                            threading.Thread(target=ai_edit, args=(st, v.builder, b["id"]), daemon=True).start()
                    return self._json({"ok": True, "id": b["id"], "instruction": b["instruction"]})
                if path == "/open":                     # ({rel}: a gallery design's viewer)
                    return self._json({"ok": True, "url": gallery_open(str(body.get("rel")))})
                if path == "/api/chat":                 # ({text, marks?...}: a message for Claude Code; marks as feedback)
                    text = str(body.get("text") or "").strip()[:8000]
                    bundle = st.save_feedback({**body, "apply": "chat"}) if body.get("marks") or body.get("pins") \
                        or body.get("selected") else None
                    if bundle:
                        st.set_feedback(bundle["id"], status="chat")
                    if not text and not bundle:
                        return self._json({"ok": False, "error": "empty message"})
                    if body.get("mode") != "fast" and v.chat.agent_listening():   # (the terminal session answers)
                        v.chat.to_agent(text or "(see the marks)", bundle)
                        return self._json({"ok": True, "to": "terminal"})
                    ok = v.chat.send(text or "(see the marks)", bundle)
                    return self._json({"ok": ok, "error": None if ok else "Claude is still answering the last message"})
                if path == "/api/chat/stop":
                    v.chat.stop()
                    return self._json({"ok": True})
                if path == "/api/chat/clear":
                    v.chat.clear()
                    return self._json({"ok": True})
                if path == "/api/look":                 # ({v, dir, aspect, fov, hide}: a studio render of this view)
                    return self._json(v.looks.request(int(body["v"]), body.get("dir") or [1, -1.25, 0.75],
                                                      float(body.get("aspect") or 1.33), float(body.get("fov") or 26),
                                                      body.get("hide") or ()))
                if path == "/api/drawings":             # ({v}: the build sheet, drawn in the background)
                    return self._json(make_drawings(st, int(body["v"])))
                if path == "/api/assembly":             # ({v}: the assembly video, made in the background)
                    return self._json(make_assembly(st, int(body["v"])))
                if path == "/api/motion":               # ({v, param, frames}: sweep a MOTION parameter)
                    return self._json(v.motion.request(int(body["v"]), str(body["param"]), int(body.get("frames") or 16)))
                if path == "/api/prewarm":              # (the person started drawing: warm the model's cache)
                    if st.program and llm_available():
                        threading.Thread(target=prewarm, args=(Path(st.program).read_text(),), daemon=True).start()
                    return self._json({"ok": True})
                if path == "/api/feedback/gate":        # ({id, decision: hold | apply | discard}: the AI edit's diff)
                    ok = ai_gate(str(body["id"]), str(body["decision"]))
                    if ok:
                        st.emit("ai_gate", id=str(body["id"]), decision=str(body["decision"]))
                    return self._json({"ok": ok})
                if path == "/api/feedback/cancel":
                    fid = str(body["id"])
                    st.set_feedback(fid, status="cancelled")
                    st.emit("feedback_done", id=fid, ok=False, note="withdrawn")
                    return self._json({"ok": True})
                if path == "/api/open":                 # ({out}: that design's viewer, reused or started)
                    want = str(body["out"])
                    row = next((r for r in recent(st.out) if r["out"] == want), None)
                    if not row or not row.get("program") or not Path(row["program"]).is_file():
                        return self._json({"ok": False, "error": "not a design this viewer knows"}, 404)
                    return self._json({"ok": True, "url": launch(row["program"], want, open_browser=False, watch=True)})
                if path == "/api/tier":
                    v.builder.full = body.get("tier") == "full"
                    return self._json({"ok": True, "tier": "full" if v.builder.full else "quick"})
                return self._json({"ok": False, "error": "no such action"}, 404)
            except (KeyError, ValueError, TypeError, OSError) as e:
                return self._json({"ok": False, "error": f"{type(e).__name__}: {e}"}, 400)

    return H


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def _recent_file() -> Path:
    return Path(os.getenv("STUDIO_VIEW_RECENT") or (Path.home() / ".cache" / "prometheus" / "studio_views.json"))


def remember(out: Path, program: Optional[str]) -> None:
    """this viewer's folder in the list the page's switcher shows (the last 30; throwaway test folders left out)"""
    if not program or "pytest-of-" in str(out):
        return
    f = _recent_file()
    try:
        f.parent.mkdir(parents=True, exist_ok=True)
        rows = [r for r in (_read_json(f, []) or []) if r.get("out") != str(out)]
        rows.insert(0, {"out": str(out), "program": program, "t": _now()})
        _atomic_write(f, json.dumps(rows[:30], indent=1))
    except OSError:
        pass


def recent(current: Path) -> List[dict]:
    rows = []
    for r in _read_json(_recent_file(), []) or []:
        o = Path(r.get("out") or "")
        if not (o / "view" / "state.json").exists():
            continue
        st = _read_json(o / "view" / "state.json", {}) or {}
        vs = sorted(o.glob("versions/v[0-9][0-9][0-9][0-9]"))
        rows.append({"out": str(o), "program": r.get("program"), "name": Path(r.get("program") or "?").name,
                     "current": st.get("current"), "versions": len(vs), "t": r.get("t"), "this": o == current})
    return rows


def serve(program: Optional[str], out: str, port: int = 0, open_browser: bool = True, block: bool = True, **kw):
    v = Viewer(program, out, **kw)
    remember(v.store.out, v.store.program)
    srv = _Server(("127.0.0.1", port), make_handler(v))
    url = f"http://127.0.0.1:{srv.server_address[1]}/"
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    _atomic_write(v.store.out / "viewer.json", json.dumps({"url": url, "pid": os.getpid(), "program": v.store.program,
                                                          "code": _code_stamp()}))
    print(f"studio viewer: {url}  (Ctrl-C to stop)", file=sys.stderr, flush=True)
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    if block:
        try:                                            # (SIGTERM: close the builds too, as Ctrl-C does)
            signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
        except ValueError:
            pass
        idle = idle_limit_s()
        try:
            while True:
                time.sleep(min(30.0, idle / 4) if idle > 0 else 3600)
                if idle > 0 and v.idle_s() >= idle:      # nobody looking, nothing building: an agent's round left
                    print(f"studio viewer: idle {idle / 60:g} min (no page open, no build): exiting", file=sys.stderr,
                          flush=True)
                    break
        except KeyboardInterrupt:
            pass
        finally:
            v.close()
            srv.shutdown()
            try:                                        # (the next round starts a fresh one instead of a dead address)
                if (_read_json(v.store.out / "viewer.json", {}) or {}).get("pid") == os.getpid():
                    (v.store.out / "viewer.json").unlink()
            except OSError:
                pass
    return srv, url, v


def idle_limit_s() -> float:
    """how long a viewer with no page connected and no build running stays up (STUDIO_VIEW_IDLE_MIN, default 20 min;
    0: for ever). Every agent_build round starts or reuses one, so without it they piled up (about 30 found running
    for hours on one Mac)."""
    try:
        return max(0.0, float(os.getenv("STUDIO_VIEW_IDLE_MIN", "20"))) * 60
    except ValueError:
        return 1200.0


def unattended() -> bool:
    """no person at this terminal: PROMETHEUS_NO_VIEW=1, or none of stdin / stdout / stderr is a terminal (an agent's
    command, a scheduled run, CI). Such a run never opens a browser tab (PROMETHEUS_OPEN_BROWSER=1 forces it); a viewer
    the person opened (studio_view prog out/) still shows its rounds."""
    if os.getenv("PROMETHEUS_OPEN_BROWSER") == "1":
        return False
    if os.getenv("PROMETHEUS_NO_VIEW"):
        return True
    try:
        return not any(f.isatty() for f in (sys.stdin, sys.stdout, sys.stderr) if f is not None)
    except (ValueError, AttributeError):
        return True


def harness_stamp() -> float:
    """when the code that makes a design's geometry last changed (occ_services/, the geometry pass): a build older than
    it is rebuilt on open, so a design shows a part's new catalogue model instead of the box it was built with"""
    return max(q.stat().st_mtime for q in [HERE / "studio_view_geom.py", *(BACKEND / "occ_services").glob("*.py")])


def _code_stamp() -> float:
    return max(q.stat().st_mtime for q in [HERE / "studio_view.py", HERE / "studio_view_geom.py", *ASSETS.glob("*.*")])


def launch(program: str, out: str, open_browser: bool = True, watch: bool = False, build_first: bool = False,
           env: Optional[Dict[str, str]] = None) -> Optional[str]:
    """a viewer for ``out`` in the background, once: one already up (on the same code) is reused, so a run-edit-run
    loop keeps one tab; returns its address"""
    import socket
    import urllib.request
    f = Path(out) / "viewer.json"
    Path(out).mkdir(parents=True, exist_ok=True)
    try:
        info = json.loads(f.read_text())
        if info.get("code") == _code_stamp():
            urllib.request.urlopen(info["url"] + "api/state", timeout=1.5)
            return info["url"]
        if info.get("pid"):                             # (only the viewer itself: a stale file's pid may be reused)
            alive = json.loads(urllib.request.urlopen(info["url"] + "api/state", timeout=1.5).read()).get("pid")
            if alive == info["pid"]:
                os.kill(info["pid"], signal.SIGTERM)
    except Exception:
        pass
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    args = [sys.executable, "-m", "cad_bench.studio_view", str(Path(program).resolve()), str(Path(out).resolve()),
            "--port", str(port)] + ([] if open_browser else ["--no-open"]) + ([] if watch else ["--no-watch"]) \
        + ([] if build_first else ["--no-build"])
    subprocess.Popen(args, cwd=str(BACKEND), start_new_session=True, stdin=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env={**os.environ, **(env or {})})
    url = f"http://127.0.0.1:{port}/"
    for _ in range(60):
        try:
            urllib.request.urlopen(url + "api/state", timeout=0.5)
            break
        except Exception:
            time.sleep(0.25)
    return url


def round_started(program: str, out: str, tier: str = "quick") -> Optional[str]:
    """agent_build --view, before its round: the viewer up (started or reused) and told a round is running"""
    url = launch(program, out, open_browser=not (os.getenv("STUDIO_VIEW_NO_OPEN") or unattended()), watch=False,
                 build_first=False)
    Store(out, program).emit("stage", v=None, stage="agent", message=f"agent_build round running ({tier} tier)...")
    try:                                                 # (the geometry in the viewer within seconds; publish fills it)
        import urllib.request
        tf = Path(out) / "view" / "token"
        for _ in range(20):                              # (a viewer just launched writes it as it starts)
            if tf.exists():
                break
            time.sleep(0.25)
        rq = urllib.request.Request(url + "api/preview", data=b"{}", headers={"Content-Type": "application/json",
                                                                               "X-Studio-Token": tf.read_text().strip()})
        n = json.loads(urllib.request.urlopen(rq, timeout=5).read()).get("v")
        _atomic_write(Path(out) / "agent_round.json", json.dumps({"v": n, "hash": code_hash(Path(program).read_text())}))
    except Exception:
        pass
    return url


def round_event(out: str, program: str, kind: str, **kw) -> None:
    """agent_build --view, while its round runs: its news into the version round_started previewed (the first look,
    each check's findings so far), so the page shows the picture and the findings as they land, not at the end"""
    try:
        r = json.loads((Path(out) / "agent_round.json").read_text())
    except (OSError, ValueError):
        return
    n = r.get("v")
    if n is None:
        return
    st = Store(out, program)
    if kind == "look":
        d = st.vdir(n)
        try:
            shutil.copy2(kw["path"], d / "look.png")
        except OSError:
            return
        st.emit("renders", v=n, images=[f"versions/{d.name}/{f}" for f in REVIEW_IMAGES if (d / f).exists()],
                seconds=kw.get("seconds"), first_look=True)
    else:
        st.emit(kind, v=n, **kw)


def _preview_version(st: "Store", out: Path, code: str) -> Optional[int]:
    """the version round_started asked the viewer to preview, if it is this code: waited for (its geometry pass, a few
    seconds) so the round's results land in it after, never under it"""
    try:
        r = json.loads((out / "agent_round.json").read_text())
        (out / "agent_round.json").unlink()
    except (OSError, ValueError):
        return None
    n = r.get("v")
    if n is None or r.get("hash") != code_hash(code):
        return None
    t = time.time()
    while time.time() - t < 60 and st.meta(n).get("status") in ("queued", "geometry", None):
        time.sleep(0.5)
    return n if st.meta(n).get("status") in ("checks", "agent", "error", "superseded") else None


def publish(out: str, program: str, summary: dict, source: str = "agent_build", colors: Optional[dict] = None,
            since: Optional[float] = None, materials: Optional[dict] = None, process: Optional[dict] = None,
            placeholders: Optional[dict] = None, references: Optional[dict] = None) -> int:
    """agent_build's round (``--view``) as a version: its code, the GLBs and images THIS round wrote to ``out``
    (modified after ``since``, the round's start: never an earlier round's), its summary (``colors``: the runner's
    parsed COLORS). A failed round is kept as a version with its error; the current version stays the last good one."""
    st = Store(out, program)
    o = Path(out)
    ok = bool(summary.get("ok"))
    fresh = lambda f: f.exists() and (since is None or f.stat().st_mtime >= since - 1)
    code = Path(program).read_text()
    n = _preview_version(st, o, code)                  # (the round's geometry preview, when the program is unchanged)
    if n is None:
        n = st.new_version(code, source, "agent_build round" + (" (full tier)" if summary.get("tier") == "full" else ""))
    else:
        st.update_meta(n, label="agent_build round" + (" (full tier)" if summary.get("tier") == "full" else ""))
    d = st.vdir(n)
    srcs = [r.get("source") for r in (summary.get("solidcraft") or []) if r.get("source")]
    if srcs and not st.meta(n).get("designs"):           # (the SolidCraft designs the round read, as they are)
        st.snapshot_designs(n, read_designs(srcs))
    parts = []
    sys.path.insert(0, str(BACKEND / "occ_services"))
    from occ_services.occ_runner import _safe_name  # noqa: E402  (the runner's file names)
    from cad_bench.studio_view_geom import mesh_sig, scheme
    hexc = lambda v: v if isinstance(v, str) else "#%02x%02x%02x" % tuple(int(c) for c in v[:3])
    declared = {k: hexc(v) for k, v in (colors or {}).items()}
    bought = set(summary.get("purchased") or [])
    cols = scheme([p["name"] for p in summary.get("parts") or []], declared, bought)
    for p in (summary.get("parts") or []) if ok else []:
        f = f"{_safe_name(p['name'])}.glb"
        if fresh(o / f):
            shutil.copy2(o / f, d / f)
        sha = mesh_sig(d / f) if (d / f).exists() else None
        parts.append({"name": p["name"], "glb": f if (d / f).exists() else None, "sha": sha, "bbox": None,
                      "color": cols[p["name"]], "color_declared": p["name"] in declared, "purchased": p["name"] in bought,
                      **({"material": materials[p["name"]]} if p["name"] in (materials or {}) else {}),
                      **({} if p["name"] in bought else {"process": (process or {}).get(p["name"], "print")}),   # (as the geometry pass)
                      **({"placeholder": placeholders[p["name"]]} if p["name"] in (placeholders or {}) else {}),
                      **({"reference": references[p["name"]]} if p["name"] in (references or {}) else {})})
    if ok and not parts and fresh(o / "model.glb"):
        shutil.copy2(o / "model.glb", d / "model.glb")
        parts = [{"name": "model", "glb": "model.glb", "bbox": None, "color": None, "purchased": False}]
    _atomic_write(d / "geom.json", json.dumps({"parts": parts, "colors": {}, "explode": {}, "seconds": {}}, indent=1))
    for f in REVIEW_IMAGES if ok else ():
        if fresh(o / f):
            shutil.copy2(o / f, d / f)
    if ok and fresh(o / "drawings.pdf"):
        shutil.copy2(o / "drawings.pdf", d / "drawings.pdf")
    _atomic_write(d / "summary.json", json.dumps(summary, indent=1, default=str))
    st.update_meta(n, status="done" if ok else "error", error=summary.get("error"),
                   traceback=(summary.get("traceback") or "")[-3000:] or None,
                   n_feedback=len(summary.get("feedback") or []) if ok else None,
                   tier=summary.get("tier"), seconds=summary.get("timings"))
    st.emit("build", v=n, source=source, label="agent_build round")
    if not ok:
        st.emit("build_done", v=n, status="error", error=summary.get("error"), traceback=(summary.get("traceback") or "")[-3000:])
        return n
    st.set_current(n)
    st.emit("geometry", v=n, parts=len(parts))
    st.emit("checks", v=n, ok=True, n_feedback=len(summary.get("feedback") or []))
    st.emit("renders", v=n, images=[f"versions/{d.name}/{f}" for f in REVIEW_IMAGES if (d / f).exists()])
    st.emit("build_done", v=n, status="done", n_feedback=len(summary.get("feedback") or []))
    for fid in st.feedback_ids():                      # (feedback the agent took is answered by this round)
        b = st.feedback(fid)
        if b.get("status") == "taken" and b.get("by") != "llm":
            st.set_feedback(fid, status="applied", applied_in=n)
            st.emit("feedback_done", id=fid, ok=True, v=n, note=f"applied in v{n:04d}")
    return n


# ---------------------------------------------------------------------------------------------------------------
# The agent's side: next / done / say / wait / status
# ---------------------------------------------------------------------------------------------------------------

def next_feedback(out: str, wait: float = 0.0, peek: bool = False) -> Optional[dict]:
    st = Store(out)
    t0 = time.time()
    while True:
        if wait:                                        # (an agent is listening: the chat panel talks to it)
            (st.view / "agent_listening").touch()
        b = st.take_next(peek)
        if b or time.time() - t0 >= wait:
            return b
        time.sleep(0.5)


def wait_verdict(out: str, timeout: float = 540.0) -> dict:
    """the summary of the build of the program file as it is now (the viewer's watcher builds it): waits for it"""
    st = Store(out)
    h = code_hash(Path(st.program).read_text()) if st.program else None
    t0 = time.time()
    while time.time() - t0 < timeout:
        for n in reversed(st.version_numbers()):
            m = st.meta(n)
            if m.get("hash") != h:
                continue
            if m.get("designs") and m.get("design_hash") != design_hash(read_designs(m["designs"].values())):
                break                                   # (a SolidCraft design saved since: its build is still to come)
            if m.get("status") in ("done", "error"):
                info = st.version_info(n)
                s = info.get("summary") or (
                    {"ok": True, "feedback": [], "checks": "not run: the viewer runs with --no-checks"} if m.get("status") == "done"
                    else {"ok": False, "error": m.get("error"), "traceback": (m.get("traceback") or "")[-2500:]})
                return {"version": n, "status": m.get("status"), "seconds": m.get("seconds"), **s}
            if m.get("status") != "superseded":
                break
        time.sleep(0.5)
    return {"ok": False, "error": f"no finished build of the current program within {timeout:g} s (is the viewer "
                                  f"running with --watch? python -m cad_bench.studio_view PROG {out})"}


def main(argv: List[str]) -> int:
    import argparse
    cmds = {"next", "done", "say", "wait", "status", "_render", "_checks"}
    if argv and argv[0] == "tidy":
        print(json.dumps(tidy()))
        return 0
    if argv and argv[0] in cmds:
        cmd, rest = argv[0], argv[1:]
        if cmd == "_render":
            return render_version(rest[0])
        if cmd == "_checks":
            return checks_round(rest[0], rest[1], "--full" in rest)
        ap = argparse.ArgumentParser(prog=f"studio_view {cmd}")
        ap.add_argument("out")
        if cmd == "next":
            ap.add_argument("--wait", type=float, default=0.0, help="seconds to wait for feedback (0: answer now)")
            ap.add_argument("--peek", action="store_true", help="show it, do not mark it taken")
            ap.add_argument("--full", action="store_true", help="the whole bundle (every screen point of every mark)")
        elif cmd == "done":
            ap.add_argument("id")
            ap.add_argument("note", nargs="?", default="")
        elif cmd == "say":
            ap.add_argument("text")
            ap.add_argument("--parts", default="")
            ap.add_argument("--at", default="", help="x,y,z (model mm): a point to show on the model")
        elif cmd == "wait":
            ap.add_argument("--timeout", type=float, default=540.0)
        a = ap.parse_args(rest)
        if not Path(a.out).is_dir():
            print(f"{a.out}: no such folder", file=sys.stderr)
            return 2
        if cmd == "next":
            b = next_feedback(a.out, a.wait, a.peek)
            if b and not a.full:                         # (compact: what the agent acts on; --full for the raw marks)
                b = {k: b[k] for k in ("id", "status", "version", "program", "text", "instruction", "parts", "images",
                                       "selected", "pins", "view", "camera") if b.get(k)} \
                    | {"marks": [{k: m[k] for k in ("kind", "parts", "center3d", "note") if m.get(k)} for m in b.get("marks") or []],
                       "bundle": str(Path(a.out).resolve() / "feedback" / b["id"] / "bundle.json")}
            print(json.dumps(b or {"none": True, "hint": "no pending feedback; --wait 540 blocks until some comes"}, indent=1))
            return 0 if b else 1
        if cmd == "done":
            st = Store(a.out)
            cur = st.state.get("current")
            st.set_feedback(a.id, status="applied", note=a.note, done=_now(), **({"applied_in": cur} if cur else {}))
            st.emit("feedback_done", id=a.id, ok=True, note=a.note or "done", v=cur)
            if st.feedback(a.id).get("chat"):
                Chat(st).reply(a.note, True)
            return 0
        if cmd == "say":
            at = [float(x) for x in a.at.split(",")][:3] if a.at else None
            st = Store(a.out)
            st.emit("say", text=a.text[:2000], parts=[p for p in a.parts.split(",") if p], by="agent",
                    **({"at": at} if at and len(at) == 3 else {}))
            if Chat(st).log().get("waiting"):            # (a chat message is open: the line is part of the answer)
                Chat(st).reply(a.text[:20000], False)
            return 0
        if cmd == "wait":
            r = wait_verdict(a.out, a.timeout)
            print(json.dumps(r, indent=1, default=str))
            return 0 if r.get("ok") and not r.get("feedback") else (2 if r.get("ok") else 1)
        if cmd == "status":
            st = Store(a.out)
            info = _read_json(st.out / "viewer.json", {}) or {}
            pend = [f for f in st.feedback_ids() if st.feedback(f).get("status") == "pending"]
            vs = st.versions()
            print(json.dumps({"viewer": info.get("url"), "program": st.program, "current": st.state.get("current"),
                              "latest": vs[-1] if vs else None, "pending_feedback": pend}, indent=1))
            return 0
    ap = argparse.ArgumentParser(prog="python -m cad_bench.studio_view", description=__doc__.split("\n\n")[0])
    ap.add_argument("program", nargs="?", help="the design program (build123d, the harness's conventions); none: the "
                                               "start page of cad_bench/projects' designs")
    ap.add_argument("out", nargs="?", help="the output folder (versions, feedback, events)")
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--no-open", action="store_true", help="print the address, do not open a browser")
    ap.add_argument("--full", action="store_true", help="the full tier of checks for every build (default quick)")
    ap.add_argument("--no-watch", action="store_true", help="do not rebuild when the program file changes")
    ap.add_argument("--no-build", action="store_true", help="do not build at start (show what out/ has)")
    ap.add_argument("--no-checks", action="store_true", help="geometry and renders only")
    ap.add_argument("--no-renders", action="store_true", help="geometry and checks only")
    a = ap.parse_args(argv)
    if a.program is None:                              # (the start page: pick one of the repository's designs)
        start_page(a.port, not a.no_open)
        return 0
    if a.out is None:
        ap.error("the output folder is needed with a program")
    if not Path(a.program).is_file():
        print(f"{a.program}: no such program", file=sys.stderr)
        return 2
    a.program = _sc_program(a.program)
    serve(a.program, a.out, a.port, not a.no_open, full=a.full, watch=not a.no_watch, renders=not a.no_renders,
          checks=not a.no_checks, build_first=not a.no_build)
    return 0


def _sc_program(prog: str) -> str:
    """a bare SolidCraft design (.sc) opens through the harness program scraft.program writes for it"""
    if not str(prog).endswith(".sc"):
        return prog
    sys.path.insert(0, str(BACKEND / "occ_services"))
    import scraft
    return scraft.program(prog)


# ------------------------------------------------------------------------------------------------------- start page
PROJECTS = HERE / "projects"
RENDERS = BACKEND.parent / "docs" / "renders"


def _studio_home() -> Path:
    return Path(os.getenv("STUDIO_VIEW_HOME") or (Path.home() / "prometheus_studio"))


def gallery_designs() -> List[dict]:
    """the designs in cad_bench/projects (a file that sets ``parts`` or ``result`` at top level): name, folder, path,
    a thumbnail if one exists (docs/renders/<name>*.png, else the newest thumb of an earlier viewer of it), archived"""
    rows = []
    cfg = gallery_config()
    files = sorted(list(PROJECTS.glob("*.py")) + list(PROJECTS.glob("*/*.py")))
    stems = {f.stem for f in files}
    for f in files:
        try:
            text = f.read_text(errors="replace")
        except OSError:
            continue
        rel = str(f.relative_to(PROJECTS))
        listed = any(r == rel for g in cfg["showcase"].values() for r, _ in g)
        if not listed and not re.search(r"^(parts|result)\s*=", text, re.M):   # (a showcase entry is a design however
            continue                                                           #  it sets its parts)
        if any(fnmatch.fnmatch(rel, h) for h in cfg["hide"]):      # (names or patterns: iron_mk/*)
            continue
        key = rel[:-3].replace("/", "__")
        thumb = None
        alts = sorted((q for q in RENDERS.glob(f"{f.stem}_*.png")    # (not another design's: rc_car_* vs rc_car_autonomy)
                       if not any(o != f.stem and o.startswith(f.stem + "_") and q.stem.startswith(o) for o in stems)),
                      key=lambda q: ("hero" not in q.name, q.name))   # (a hero render, not a chart)
        pick = cfg["thumbs"].get(rel)
        for cand in [*([RENDERS / pick] if pick else []), PROJECTS / "gallery_thumbs" / f"{key}.jpg",   # (the cards: one
                     RENDERS / f"{f.stem}.png", *alts[:1]]:                                             #  render style)
            if cand.is_file():
                thumb = cand
                break
        if thumb is None and (PROJECTS / "gallery_thumbs" / f"{key}.jpg").is_file():   # (previews in the repository)
            thumb = PROJECTS / "gallery_thumbs" / f"{key}.jpg"
        if thumb is None and (_studio_home() / "_thumbs" / f"{key}.png").is_file():
            thumb = _studio_home() / "_thumbs" / f"{key}.png"
        vd = _studio_home() / key / "versions"
        ts = next(([vd2 / f] for vd2 in sorted(vd.glob("v*"), reverse=True)            # (the newest version's own picture:
                   for f in ("view.jpg", "render.png", "thumb.png") if (vd2 / f).exists()), [])   #  the viewer's, then colour)
        if ts and (thumb is None or ts[-1].stat().st_mtime > thumb.stat().st_mtime):    # (a build newer than the
            thumb = ts[-1]                                                               #  repository's picture)
        doc = re.search(r'^"""\s*\n?(.+?)\n', text, re.S)
        rows.append({"rel": rel, "key": key, "name": cfg["names"].get(rel, f.stem.replace("_", " ")), "folder": f.parent.name if f.parent != PROJECTS else "",
                     "thumb": str(thumb) if thumb else None, "about": cfg["about"].get(rel, doc.group(1).strip()[:140] if doc else ""),
                     "archived": "# ARCHIVED" in text[:400], "opened": (_studio_home() / key).is_dir(),
                     "verdict": _verdict(key), "reference": rel in cfg["reference"],
                     "build_s": next((t for g in cfg["showcase"].values() for r, t in g if r == rel), None)})
    return rows


# the showcase, reference designs, card names and hidden designs: cad_bench/projects/gallery.json, read on every call
# (so a running viewer's /gallery is current the moment the file changes)
GALLERY_JSON = PROJECTS / "gallery.json"


def gallery_config() -> dict:
    g = _read_json(GALLERY_JSON, {}) or {}
    return {"showcase": {k: [tuple(x) for x in v] for k, v in (g.get("showcase") or {}).items()},
            "reference": set(g.get("reference") or []), "names": g.get("names") or {}, "hide": set(g.get("hide") or []),
            "thumbs": g.get("thumbs") or {}, "about": g.get("about") or {}}


def display_name(program: Optional[str]) -> Optional[str]:
    """a design's name for people: the gallery's name, else its file name in words (phone_stand.py -> Phone stand)"""
    if not program:
        return None
    p = Path(program)
    try:
        rel = str(p.resolve().relative_to(PROJECTS.resolve()))
    except ValueError:
        rel = p.name
    n = gallery_config()["names"].get(rel) or p.stem.replace("_", " ").strip()
    return n[:1].upper() + n[1:]


def _verdict(key: str) -> Optional[str]:
    """the latest checked build of the opened copy: 'clean', 'N to fix', 'error', or None (never opened)"""
    vs = sorted((_studio_home() / key / "versions").glob("v*/summary.json"))
    if not vs:
        return None
    sm = _read_json(vs[-1], {}) or {}
    if sm.get("error"):                                 # (the model built; the checks stopped, e.g. at the CPU limit)
        return "checks unfinished"
    n = len(sm.get("feedback") or [])
    return "clean" if sm.get("ok") and not n else f"{n} to fix"


START_HTML = """<!DOCTYPE html><html lang="en" data-theme="light"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Prometheus · Designs</title>
<meta name="studio-token" content="__TOKEN__"><link rel="stylesheet" href="/assets/vendor/fonts.css"><link rel="stylesheet" href="/assets/style.css">
<link rel="icon" type="image/png" href="/assets/prometheus_icon.png">
<style>
html,body{overflow:auto!important;height:auto!important}body{background:var(--bg)} .sp{max-width:1240px;margin:0 auto;padding:30px 24px 70px}
.top{display:flex;align-items:center;gap:12px;margin-bottom:6px} .top img{width:34px;height:34px}
.top .wm{font-family:var(--disp);font-size:26px;font-weight:700;letter-spacing:.06em;text-transform:uppercase;color:var(--fg)}
.top .sub{font-size:10.5px;letter-spacing:.12em;text-transform:uppercase;color:#8a5f19;background:#fbf4e4;border:1px solid #ecd6a8;border-radius:20px;padding:2px 10px;font-weight:600}
.lead{color:var(--fg3);margin:4px 0 22px;font-size:13.5px;max-width:760px;line-height:1.55}
.bar{display:flex;gap:10px;align-items:center;margin-bottom:6px}
.bar input{flex:1;max-width:380px;background:var(--panel);color:var(--fg);border:1px solid var(--line);border-radius:10px;padding:9px 13px;font:inherit;font-size:13.5px;outline:none}
.bar input:focus{border-color:var(--gold);box-shadow:0 0 0 3px rgba(185,133,44,.15)}
h2{font-family:var(--disp);font-size:15px;letter-spacing:.08em;text-transform:uppercase;color:var(--fg2,var(--fg));margin:28px 0 12px;display:flex;align-items:center;gap:10px}
h2::after{content:"";flex:1;height:1px;background:var(--line)}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:14px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;overflow:hidden;cursor:pointer;transition:transform .14s,box-shadow .14s,border-color .14s}
.card:hover{transform:translateY(-3px);border-color:var(--gold);box-shadow:0 10px 26px rgba(24,33,43,.12)}
.card .im{aspect-ratio:4/3;background:#eef1f4 center/contain no-repeat;display:flex;align-items:center;justify-content:center;font-family:var(--disp);font-size:32px;font-weight:700;color:#b8c1cb}
.card .t{padding:10px 12px 12px} .card .n{font-weight:600;font-size:14px;text-transform:capitalize;color:var(--fg)}
.card .a{font-size:11.5px;color:var(--fg3);margin-top:4px;line-height:1.4;height:2.8em;overflow:hidden}
.bd{display:flex;flex-wrap:wrap;gap:5px;margin-top:8px}
.b{font-size:10.5px;border-radius:20px;padding:1px 8px;border:1px solid var(--line);color:var(--fg3);font-weight:500}
.b.ref{color:#8a5f19;background:#fbf4e4;border-color:#ecd6a8} .b.ok{color:#17784a;background:#e8f7ef;border-color:#b6e3cb}
.b.bad{color:#b23b3b;background:#fdeeee;border-color:#f3c4c4} .b.slow{color:#6b5a1d}
.card.busy{opacity:.55;pointer-events:none} details.all>summary{cursor:pointer;color:var(--fg3);margin:30px 0 12px;font-size:13px;font-weight:500}
.mini{grid-template-columns:repeat(auto-fill,minmax(170px,1fr))} .mini .card .a{display:none}
[data-theme=dark] .card .im{background-color:#1d232c} [data-theme=dark] .top .sub,[data-theme=dark] .b.ref{color:var(--gold2);background:rgba(226,180,92,.08);border-color:rgba(226,180,92,.35)}
@media (max-width:600px){.sp{padding:20px 16px 50px}.grid{grid-template-columns:1fr 1fr;gap:10px}
.card .im{aspect-ratio:1}.card .a{display:none}.card .t{padding:7px 10px 9px}.card .n{font-size:13px}.bd{margin-top:5px;gap:4px}.b{font-size:10px;padding:0 6px}}
</style></head><body><div class="sp">
<div class="top"><img src="/assets/prometheus_icon.png" alt=""><span class="wm">Prometheus</span><span class="sub">AI CAD Harness</span></div>
<p class="lead">Designs made with the harness. Click one to open it in the viewer: rotate it, see how each part is made,
read its checks, and ask Claude about it in the chat. Each opens as a copy in __HOME__, so the repository's file is not changed.</p>
<div class="bar"><input id="q" placeholder="Filter designs" autofocus><span id="n" style="color:var(--fg3);font-size:12.5px"></span></div>
<div id="list"></div></div>
<script>
const D = __DESIGNS__, SHOW = __SHOWCASE__, RECENT = __RECENT__, tok = document.querySelector('meta[name=studio-token]').content;
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const by = new Map(D.map(d => [d.rel, d]));
function speed(s) { return s == null ? '' : s < 60 ? `<span class="b">opens in ~${Math.max(1, Math.round(s))} s</span>` : `<span class="b slow">large: first build ${Math.round(s / 60)}+ min</span>`; }
function card(d) {
  const v = d.verdict === 'clean' ? '<span class="b ok">checks clean</span>' : d.verdict ? `<span class="b ${/to fix/.test(d.verdict) ? 'bad' : ''}">${esc(d.verdict)}</span>` : '';
  return `<div class="card" data-rel="${esc(d.rel)}"><div class="im" ${d.thumb ? `style="background-image:url('/thumb/${encodeURIComponent(d.key)}?v=${d.tv || ''}')"` : ''}>${d.thumb ? '' : esc(d.name.slice(0, 2).toUpperCase())}</div>
  <div class="t"><div class="n">${esc(d.name)}</div><div class="a">${esc(d.about || '')}</div>
  <div class="bd">${d.reference ? '<span class="b ref" title="kept passing every check as the harness changes">reference</span>' : ''}${v}${speed(d.build_s)}${d.opened && !d.verdict ? '<span class="b">opened</span>' : ''}</div></div></div>`;
}
function render() {
  const q = document.getElementById('q').value.toLowerCase(), hit = d => d && (!q || (d.rel + ' ' + d.about).toLowerCase().includes(q));
  let html = '', n = 0; const shown = new Set();
  const rec = RECENT.filter(r => !q || r.name.toLowerCase().includes(q));      // (what was just made: its own session)
  if (rec.length) html += `<h2>Recent</h2><div class="grid">${rec.map(r => `<div class="card" data-out="${esc(r.out)}"><div class="im" ${r.thumb ? `style="background-image:url('/rthumb?out=${encodeURIComponent(r.out)}&tv=${r.tv}')"` : ''}>${r.thumb ? '' : esc(r.name.slice(0, 2).toUpperCase())}</div>
  <div class="t"><div class="n">${esc(r.name)}</div><div class="a">Your session: ${r.versions} version${r.versions > 1 ? 's' : ''}, edited ${esc(new Date(r.t * 1000).toLocaleString())}</div><div class="bd"></div></div></div>`).join('')}</div>`;
  for (const [g, rows] of Object.entries(SHOW)) {
    const ds = rows.map(([rel]) => by.get(rel)).filter(hit); ds.forEach(d => shown.add(d.rel)); n += ds.length;
    if (ds.length) html += `<h2>${esc(g)}</h2><div class="grid">${ds.map(card).join('')}</div>`;
  }
  const rest = D.filter(d => !shown.has(d.rel) && !d.archived && hit(d)); n += rest.length;
  if (rest.length) html += `<details class="all" ${q ? 'open' : ''}><summary>All other designs and parts (${rest.length}): not checked against today's harness</summary><div class="grid mini">${rest.map(card).join('')}</div></details>`;
  document.getElementById('list').innerHTML = html || '<p class="lead">No design matches.</p>';
  document.getElementById('n').textContent = `${n} designs`;
}
document.getElementById('q').oninput = render; render();
const openCard = async e => {
  const c = e.target.closest('.card'); if (!c) return;
  const tab = e.metaKey || e.ctrlKey || e.shiftKey || e.button === 1 ? window.open('', '_blank') : null;   // (cmd / ctrl /
  if (e.button === 1) e.preventDefault();                                     //  middle click: a new tab, opened now
  if (!tab) { c.classList.add('busy'); c.querySelector('.bd').insertAdjacentHTML('beforeend', '<span class="b ref">opening...</span>'); }   //  so it is not blocked)
  const r = await fetch(c.dataset.out ? '/api/open' : '/open', { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Studio-Token': tok }, body: JSON.stringify(c.dataset.out ? { out: c.dataset.out } : { rel: c.dataset.rel }) }).then(r => r.json()).catch(e => ({ ok: false, error: String(e) }));
  if (r.ok) { if (tab) tab.location.href = r.url; else location.href = r.url; }
  else { tab?.close(); c.classList.remove('busy'); c.querySelector('.bd').insertAdjacentHTML('beforeend', `<span class="b bad">${esc(r.error || 'could not open')}</span>`); }
};
document.getElementById('list').onclick = openCard;
document.getElementById('list').onauxclick = e => { if (e.button === 1) openCard(e); };
</script></body></html>"""


def _last_edit(o: Path, home: bool, rel: str, copy: bool = True) -> Optional[float]:
    """when the design's code last changed (a version whose program differs from the one before it; harness rebuilds
    and opening it do not count), or None when it was never edited: a gallery copy whose code is still the gallery's
    (or the one it was opened with). A design made outside the gallery counts from its first version."""
    vs = sorted(o.glob("versions/v[0-9][0-9][0-9][0-9]"))
    if not vs:
        return None
    code = lambda v: (v / "program.py").read_bytes() if (v / "program.py").exists() else b""
    last, prev = None if home else vs[0].stat().st_mtime, code(vs[0])
    for v in vs[1:]:
        c = code(v)
        if c and c != prev:
            last = v.stat().st_mtime
        prev = c or prev
    src = PROJECTS / rel
    if copy and last is not None and src.is_file() and src.read_bytes() == prev:   # (a copy edited, then put back)
        return None
    return last


def _scratch(p: Path) -> bool:
    """a temp folder or an agent's worktree"""
    import tempfile
    q = str(p.resolve()) if p.exists() else str(p)
    tmp = {str(Path(tempfile.gettempdir()).resolve()), "/tmp", "/private/tmp", "/var/folders", "/private/var/folders"}
    return "/.claude/worktrees/" in q or any(q.startswith(t + "/") for t in tmp)


def gallery_recent(n: int = 8) -> List[dict]:
    """the designs people changed (studio_views.json's sessions), most recently edited first, one per design (by
    name: the gallery's copy and a session on the repo file are the same design), the gallery's hidden ones left out.
    A design only opened (looked at, parts hidden and shown again, rebuilt) is not listed. Its picture: the newest
    version's own, the viewer's snapshot of it (view.jpg: as the person saw it, finish and all) before the colour render"""
    rows, seen = [], set()
    hide = gallery_config()["hide"]
    for r in recent(Path("/")):
        name = Path(r["program"]).stem
        if name in seen or not r.get("versions"):
            continue
        o, prog = Path(r["out"]), Path(r["program"])
        if any(_scratch(p) for p in (o, prog)):         # (an agent's test run, a temp copy: not the person's work)
            continue
        home = o.parent == _studio_home()
        rel = (o.name.replace("__", "/") + ".py" if home else
               str(prog.relative_to(PROJECTS)) if prog.is_relative_to(PROJECTS) else prog.name)
        if any(fnmatch.fnmatch(rel, h) for h in hide):
            continue
        src = PROJECTS / rel
        if home and prog.is_file() and src.is_file() and prog.read_bytes() == src.read_bytes():   # (put back as it was)
            continue
        t = _last_edit(o, home or prog.is_relative_to(PROJECTS), rel, copy=home)   # (a check run on a gallery design:
                                                                                    #  not new)
        if t is None:
            continue
        seen.add(name)
        th = None
        for vd in sorted(o.glob("versions/v*"), reverse=True):
            th = next((vd / f for f in ("view.jpg", "render.png", "thumb.png") if (vd / f).exists()), None)
            if th:
                break
        rows.append({"out": r["out"], "name": name.replace("_", " "), "versions": r["versions"],
                     "t": t, "thumb": str(th) if th else None})
    rows.sort(key=lambda x: -x["t"])
    return rows[:n]


def recent_thumb(out: str) -> Optional[bytes]:
    """a Recent card's picture: the newest version's thumbnail of a folder in the recent list (no other path)"""
    row = next((r for r in gallery_recent(30) if r["out"] == out), None)
    return Path(row["thumb"]).read_bytes() if row and row.get("thumb") else None


def recent_open(out: str) -> str:
    """a Recent card: that session's own viewer (its versions and chat), reused or started"""
    row = next((r for r in recent(Path("/")) if r["out"] == out), None)
    if not row or not row.get("program") or not Path(row["program"]).is_file():
        raise ValueError("that session is gone")
    return launch(row["program"], out, open_browser=False, watch=True)


def gallery_html(token: str) -> str:
    rows = gallery_designs()
    pub = [{**{k: (bool(v) if k == "thumb" else v) for k, v in r.items()},      # (tv: a new image gets a new address,
            "tv": int(Path(r["thumb"]).stat().st_mtime) if r.get("thumb") else 0}   #  past the browser's cache)
           for r in rows]
    return START_HTML.replace("__TOKEN__", token).replace("__HOME__", str(_studio_home())).replace(
        "__DESIGNS__", json.dumps(pub).replace("</", "<\\/")).replace("__SHOWCASE__", json.dumps(gallery_config()["showcase"])).replace(
        "__RECENT__", json.dumps([{**r, "thumb": bool(r["thumb"]), "tv": int(Path(r["thumb"]).stat().st_mtime) if r["thumb"] else 0}
                                for r in gallery_recent()]).replace("</", "<\\/"))


_THUMBS: Dict[str, Any] = {"t": 0.0, "map": {}}


def gallery_thumb(key: str) -> Optional[bytes]:
    """a card's picture, small: the render scaled to 480 px as a JPEG (~40 kB, not the 1-4 MB render), kept in
    STUDIO_VIEW_HOME/_thumbs_small/ until the render is newer; the design scan is reused for a minute (one per page,
    not one per card)"""
    if time.time() - _THUMBS["t"] > 60:
        _THUMBS.update(t=time.time(), map={r["key"]: r["thumb"] for r in gallery_designs() if r["thumb"]})
    src = _THUMBS["map"].get(key)
    if not src:
        return None
    small = _studio_home() / "_thumbs_small" / f"{key}__{Path(src).stem}.jpg"   # (named by its source: a new pick is new)
    try:
        if not small.exists() or small.stat().st_mtime < Path(src).stat().st_mtime:
            from PIL import Image
            small.parent.mkdir(parents=True, exist_ok=True)
            im = Image.open(src).convert("RGB")
            im.thumbnail((480, 480))
            im.save(small, "JPEG", quality=84)
        return small.read_bytes()
    except Exception:                                   # (no Pillow, or an odd image: the render itself)
        return Path(src).read_bytes()


def gallery_open(rel: str) -> str:
    """a design of cad_bench/projects copied to STUDIO_VIEW_HOME/<key>/ (the repository's file is never edited here)
    and its viewer, started or reused: its address"""
    row = next((r for r in gallery_designs() if r["rel"] == str(rel)), None)
    if row is None:
        raise ValueError("not a design in cad_bench/projects")
    out = _studio_home() / row["key"]
    out.mkdir(parents=True, exist_ok=True)
    prog = out / Path(row["rel"]).name
    src, mark = (PROJECTS / row["rel"]).read_text(), out / "source.sha"
    copied = mark.read_text().strip() if mark.exists() else None
    if not prog.exists() or (copied == code_hash(prog.read_text()) and copied != code_hash(src)):
        prog.write_text(src)                            # (a copy nobody edited follows the repository's file)
        mark.write_text(code_hash(src))
    (out / "source.txt").write_text(str(PROJECTS / row["rel"]))
    return launch(str(prog), str(out), open_browser=False, watch=True, build_first=True,   # (the gallery's big assemblies
                  env={"STUDIO_BUILD_TIMEOUT": os.environ.get("STUDIO_BUILD_TIMEOUT", "3600")})  #  need more than 240 s)


def start_page(port: int = 0, open_browser: bool = True) -> None:
    """``python -m cad_bench.studio_view`` with no program: a page of the designs in cad_bench/projects; a click copies
    the design into STUDIO_VIEW_HOME/<name>/ (~/prometheus_studio) and opens its viewer there"""
    import webbrowser
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    token = secrets.token_urlsafe(18)
    home = _studio_home()
    tidy_later()                                        # (nothing runs while the app is closed: tidy at each start)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body: bytes, ctype, cache="no-store"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache)
            self.end_headers()
            self.wfile.write(body)

        def _host_ok(self):
            h = (self.headers.get("Host") or "").split(":")[0]
            return h in ("127.0.0.1", "localhost")

        def do_GET(self):
            if not self._host_ok():
                return self._send(403, b"bad host", "text/plain")
            path = self.path.split("?")[0]
            if path in ("/", "/gallery"):
                return self._send(200, gallery_html(token).encode(), "text/html; charset=utf-8")
            if path.startswith("/assets/"):
                f = (ASSETS / path[len("/assets/"):]).resolve()
                if ASSETS.resolve() in f.parents and f.is_file():
                    ct = {".css": "text/css", ".js": "text/javascript", ".woff2": "font/woff2", ".png": "image/png"}.get(f.suffix, "application/octet-stream")
                    return self._send(200, f.read_bytes(), ct)
            if path == "/rthumb":
                from urllib.parse import parse_qs, urlsplit
                b = recent_thumb((parse_qs(urlsplit(self.path).query).get("out") or [""])[0])
                if b:
                    return self._send(200, b, "image/jpeg" if b[:2] == b"\xff\xd8" else "image/png")
            if path.startswith("/thumb/"):
                b = gallery_thumb(path[len("/thumb/"):])
                if b:
                    return self._send(200, b, "image/jpeg" if b[:2] == b"\xff\xd8" else "image/png", "max-age=86400")
            return self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if not self._host_ok() or self.headers.get("X-Studio-Token") != token:
                return self._send(403, b"forbidden", "text/plain")
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path == "/api/open":             # (a Recent card: that session's own viewer)
                    url = recent_open(str(body.get("out")))
                elif self.path == "/open":
                    url = gallery_open(str(body.get("rel")))
                else:
                    raise KeyError(self.path)
                out_b = json.dumps({"ok": True, "url": url}).encode()
            except Exception as e:                       # noqa: BLE001
                out_b = json.dumps({"ok": False, "error": f"{type(e).__name__}: {e}"[:300]}).encode()
            return self._send(200, out_b, "application/json")

    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    url = f"http://127.0.0.1:{srv.server_address[1]}/"
    print(f"studio start page: {url}  ({len(gallery_designs())} designs; Ctrl-C to stop)", flush=True)
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
