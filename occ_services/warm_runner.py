"""
Warm runner: a fork server that keeps Python, OCP / build123d and the harness modules imported, and forks one fresh
worker process per build. A build then starts in ~30 ms instead of paying the ~2.5-4 s of imports a cold
``python occ_runner.py`` pays every round.

Isolation is the same as the cold path's: every job is its own process (forked from a parent that has imported the
libraries and NEVER runs generated code), with the job's own rlimits (``occ_runner._apply_resource_limits``: CPU
seconds, address space), its own cwd and environment, killed on timeout; a crash or a leak in one job cannot reach the
next. The worker gets the client's own stdin / stdout / stderr pipes (passed over a Unix socket, SCM_RIGHTS), so to
the caller it is the same subprocess as before: write the job on stdin, read the result marker on stdout, read the
exit status (negative = killed by that signal). ``studio.build`` uses it when ``STUDIO_WARM`` is not "0", and falls
back to the cold subprocess if the server cannot be reached.

    python -m occ_services.warm_runner status            # servers running, their keys, pids, jobs, preloaded modules
    python -m occ_services.warm_runner stop              # stop them all
    python -m occ_services.warm_runner serve SOCK KEY    # (started on demand by the client; idle exit after
                                                         #  STUDIO_WARM_IDLE_S, default 1800 s)

The server is keyed by a hash of the harness sources (occ_services/**.py, cad_bench/*.py: mtime + size), the Python
executable and the environment variables that harness modules read at import time (PROMETHEUS_*, STUDIO_*, thread
counts ...). Change any harness file and the next build starts a new server with the new code; the old one idles out.
Modules a job imported (libraries and harness modules only, never a project's own files) are imported into the
server after the job, so the next fork has them too ("learning").

Generic mode: ``run(argv=[sys.executable, "-m", "module", ...])`` runs a module's __main__ (or a script) in a warm
worker, a fast ``python -m``: ``agent_build --look`` uses it.
"""
from __future__ import annotations

import hashlib
import json
import os
import selectors
import signal
import socket
import struct
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

HERE = Path(__file__).resolve().parent              # occ_services/
BACKEND = HERE.parent
RUNNER = HERE / "occ_runner.py"
def _sock_dir() -> Path:
    return Path(os.environ.get("STUDIO_WARM_DIR", str(Path.home() / ".cache" / "prometheus" / "warm"))).expanduser().absolute()
    # (absolute: the short socket address is a hash of the path, so a relative STUDIO_WARM_DIR used from two working
    #  directories must not name one server)


IDLE_S = float(os.environ.get("STUDIO_WARM_IDLE_S", "1800"))
PROTO = 1

# a cold occ_runner's imports before it runs a job's program (its memory cap counts them; a worker's cap does not count
# what the server imported beyond them: STUDIO_WARM_INHERITED_MB)
COLD_BASE = ("numpy", "OCP", "build123d", "occ_runner", "pcad")
# imported into the server before it listens: what every build needs (the rest is learned from the jobs)
PRELOAD = ("numpy", "scipy", "scipy.optimize", "scipy.spatial", "OCP", "build123d", "trimesh", "manifold3d",
           "occ_runner", "pcad", "kinematics", "form_check", "function_check", "boards", "check_plan",
           "verification_common", "printability", "cnc_check", "structure", "precision", "tendons",
           "electrical", "thermal", "hinges", "vendor_parts", "step_colors", "render_mesh", "shellpanels", "subd",
           "rtree", "fcl", "shapely", "PIL.Image", "PIL.ImageDraw")
# never imported into the server: they start thread pools (fork would leave them broken) or are heavy and rare
NEVER = ("mitsuba", "drjit", "torch", "tensorflow", "jax", "numba", "mujoco", "cv2", "matplotlib.pyplot", "tkinter",
         "IPython", "pyoidn")
# variables that differ from job to job (a round's event file, the sandbox flag studio sets): the worker gets them,
# the server key does not (each would start a server of its own: a new one every watch-mode look round)
PER_JOB_ENV = ("STUDIO_WARM", "STUDIO_WARM_IDLE_S", "STUDIO_WARM_INNER", "STUDIO_WARM_DIR", "STUDIO_WARM_WORKER",
               "STUDIO_WARM_MAX_VM_MB", "STUDIO_WARM_INHERITED_MB", "STUDIO_LOOK", "STUDIO_LOOK_EVENTS", "PROMETHEUS_OCC_SANDBOX",
               "STUDIO_WARM_SESSION")
ENV_PREFIXES = ("PROMETHEUS_", "STUDIO_", "OMP_", "OPENBLAS_", "MKL_", "NUMEXPR_", "CSF_", "CASROOT", "PYTHON", "LD_")


# ---------------------------------------------------------------------------------------------------------------------
# key: which harness code and environment a server was started with
# ---------------------------------------------------------------------------------------------------------------------

def _harness_files() -> List[Path]:
    fs = sorted(HERE.rglob("*.py"))
    fs += sorted((BACKEND / "cad_bench").glob("*.py"))
    return fs


def server_key(env: Optional[Dict[str, str]] = None) -> str:
    env = os.environ if env is None else env
    h = hashlib.sha1(f"{PROTO}|{sys.executable}|{sys.version}".encode())
    for f in _harness_files():
        try:
            st = f.stat()
            h.update(f"{f}|{st.st_mtime_ns}|{st.st_size}\n".encode())
        except OSError:
            pass
    for k in sorted(env):
        if k.startswith(ENV_PREFIXES) and k not in PER_JOB_ENV:
            h.update(f"{k}={env[k]}\n".encode())
    return h.hexdigest()[:16]


_SHORT: List[Optional[str]] = [None]


def _short_dir() -> str:
    """a short directory for the sockets themselves (AF_UNIX paths are limited to ~104-108 bytes, and a home or cache
    directory can be longer): $XDG_RUNTIME_DIR, else the temp directory, in a 0700 directory of this user's"""
    if _SHORT[0] is not None:
        return _SHORT[0]
    import tempfile
    uid = os.getuid() if hasattr(os, "getuid") else 0
    bases = [b for b in (os.environ.get("XDG_RUNTIME_DIR"), tempfile.gettempdir(), "/tmp") if b and os.path.isdir(b)]
    for base in bases:
        d = os.path.join(base, f"prom-{uid}")
        try:
            os.makedirs(d, mode=0o700, exist_ok=True)
            st = os.stat(d)
            if (hasattr(os, "getuid") and st.st_uid != uid) or st.st_mode & 0o077:
                continue                               # (not ours, or open to others: not for our sockets)
            _SHORT[0] = d
            return d
        except OSError:
            continue
    _SHORT[0] = bases[0] if bases else "."
    return _SHORT[0]


def _addr(sp) -> str:
    """the address a server or holder whose files are at ``sp`` (its .json, .log, lock under the cache directory)
    listens on: a short path named by a hash of ``sp`` (so STUDIO_WARM_DIR still keeps servers apart)"""
    h = hashlib.sha1(str(sp).encode()).hexdigest()[:16]
    a = os.path.join(_short_dir(), f"{h}.sock")
    if len(a.encode()) > 100:                          # (a long temp directory too: the shortest place there is)
        a = f"/tmp/prom{os.getuid() if hasattr(os, 'getuid') else 0}-{h}.sock"
    return a


def _sock_path(key: str) -> Path:
    return _sock_dir() / f"w{key}.sock"


def _learnable(name: str, mod) -> bool:
    """a module the server may import for the next jobs: a library, or a harness module (occ_services/*, cad_bench/*.py,
    both in the key). Never a project's own file (it may change between builds without changing the key)."""
    if name.split(".")[0] in NEVER or name.startswith("__") or name == "__main__":
        return False
    f = getattr(mod, "__file__", None)
    if not f:
        return False                                  # builtins (already there) and namespace packages
    f = os.path.realpath(f)
    repo = str(BACKEND.parent)
    if not f.startswith(repo + os.sep):
        return True                                   # stdlib / site-packages
    p = Path(f)
    return HERE in p.parents or p.parent == BACKEND / "cad_bench"


# ---------------------------------------------------------------------------------------------------------------------
# framing: 4-byte length + JSON
# ---------------------------------------------------------------------------------------------------------------------

def _send_msg(sock: socket.socket, obj) -> None:
    b = json.dumps(obj).encode()
    sock.sendall(struct.pack("!I", len(b)) + b)


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("closed")
        buf += chunk
    return buf


def _recv_msg(sock: socket.socket):
    (n,) = struct.unpack("!I", _recv_exact(sock, 4))
    return json.loads(_recv_exact(sock, n))


# ---------------------------------------------------------------------------------------------------------------------
# server
# ---------------------------------------------------------------------------------------------------------------------

BASE_MB = [0.0]                                    # the server's address space after COLD_BASE (set in serve)
MAX_VM_MB = float(os.environ.get("STUDIO_WARM_MAX_VM_MB", "2048"))   # a cold runner is ~1.45 GB after its imports


def _vm_mb() -> float:
    """this process's address space, MB: /proc (Linux), else psutil (macOS), else the peak resident size"""
    try:
        for ln in open("/proc/self/status"):
            if ln.startswith("VmSize:"):
                return int(ln.split()[1]) / 1024.0
    except OSError:
        pass
    try:
        import psutil
        return psutil.Process().memory_info().vms / 1024.0 ** 2
    except Exception:                                  # noqa: BLE001
        pass
    try:
        import resource
        r = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss          # (bytes on macOS, KB on Linux)
        return r / 1024.0 ** 2 if sys.platform == "darwin" else r / 1024.0
    except Exception:                                  # noqa: BLE001
        return 0.0


def _threads() -> int:
    try:
        return len(os.listdir("/proc/self/task"))
    except OSError:
        pass
    try:
        import psutil
        return psutil.Process().num_threads()
    except Exception:                                  # noqa: BLE001
        return -1


def _preload(names, log) -> List[str]:
    import importlib
    import warnings
    got = []
    for n in names:
        if n.split(".")[0] in NEVER or n in sys.modules:
            continue
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                importlib.import_module(n)
            got.append(n)
        except BaseException as e:                     # noqa: BLE001 - a module that will not import is just not warm
            log(f"preload {n}: {type(e).__name__}: {e}")
    return got


def _kill_leftovers(pgid: int) -> None:
    """A finished job's group: whatever it spawned and left running (a spawned pool worker and its resource tracker)
    goes with it. Left alone they piled up: 460 orphans, 5.4 GB, on a day of builds cut short by ``| head``."""
    try:
        os.killpg(pgid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError):
        pass


def _worker(conn: socket.socket, lsock: socket.socket, fds: List[int], req: dict, learn_path: Optional[str],
            keep_fd: Optional[int] = None) -> None:
    """In the forked child: become the job's process, run it, exit. Never returns. ``keep_fd``: a session holder's
    listening socket, kept open for the session's next holder (handoff)."""
    code = 1
    try:
        if keep_fd is None:
            lsock.close()
        os.setpgid(0, 0)                               # its own group: a kill takes what it spawned too
        for sig in (signal.SIGCHLD, signal.SIGTERM, signal.SIGINT, signal.SIGHUP, signal.SIGPIPE, signal.SIGUSR1):
            signal.signal(sig, signal.SIG_DFL)
        for i, fd in enumerate(fds[:3]):
            os.dup2(fd, i)
        _close_from(3, keep_fd)                        # the server's socket, other jobs' connections, its log
        sys.stdin = open(0, "r", closefd=False)
        sys.stdout = open(1, "w", closefd=False)
        sys.stderr = open(2, "w", closefd=False)
        os.chdir(req.get("cwd") or str(BACKEND))
        os.environ.clear()
        os.environ.update(req.get("env") or {})
        os.environ["STUDIO_WARM_WORKER"] = "1"         # (incr_cache: the server prunes the cache, not a build)
        inh = int(max(0.0, _vm_mb() - BASE_MB[0]))
        if keep_fd is not None and HOLDER_INH[0] is not None:
            inh = HOLDER_INH[0]                        # a session's job: its first job's limits exactly (a job cannot
        os.environ["STUDIO_WARM_INHERITED_MB"] = str(inh)  # raise its hard limits, and the holder has the last one's);
                                                       # what it reuses of the last round counts as its own
        if keep_fd is not None:                        # a session's job: a project helper module edited since the
            try:                                       # holder's round is imported afresh (reactive.py)
                import reactive
                if reactive.purge_stale_local_modules() and reactive._R is not None:
                    reactive._R.reset()
            except Exception:                          # noqa: BLE001
                pass
        sid = (req.get("env") or {}).get("STUDIO_WARM_SESSION")
        SESSION.clear()
        if sid and req.get("session_path"):
            SESSION.update(sid=sid, path=req["session_path"], lsock_fd=keep_fd, done=False,
                           inherited_mb=int(os.environ["STUDIO_WARM_INHERITED_MB"]))
        import random                                  # a fresh process seeds its generators from the OS: so does
        random.seed()                                  # every worker (else each would repeat the server's state)
        if "numpy" in sys.modules:
            try:
                sys.modules["numpy"].random.seed()
            except Exception:                          # noqa: BLE001
                pass
        before = set(sys.modules)
        argv = list(req.get("argv") or [])
        try:
            code = _run_argv(argv)
        except SystemExit as e:
            code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
        except BaseException:                          # noqa: BLE001
            import traceback
            traceback.print_exc()
            code = 1
        try:
            sys.stdout.flush()
            sys.stderr.flush()
        except Exception:                              # noqa: BLE001
            pass
        try:                                           # what this job imported: the server imports it for the next
            new = [n for n in set(sys.modules) - before if _learnable(n, sys.modules.get(n))]
            if new and learn_path:
                with open(learn_path, "w") as f:
                    json.dump(sorted(new), f)
        except Exception:                              # noqa: BLE001
            pass
    finally:
        os._exit(code if isinstance(code, int) else 1)


def _run_argv(argv: List[str]) -> int:
    """run what ``argv`` ([python, script, ...] or [python, -m, module, ...]) would run, in this process"""
    import runpy
    args = argv[1:] if argv and (argv[0] == sys.executable or os.path.basename(argv[0]).startswith("python")) else argv
    if not args:
        raise SystemExit("warm worker: nothing to run")
    if args[0] == "-c":
        sys.argv = ["-c"] + args[2:]
        exec(compile(args[1], "<string>", "exec"), {"__name__": "__main__"})
        return 0
    if args[0] == "-m":
        mod, rest = args[1], args[2:]
        if mod in ("occ_runner", "occ_services.occ_runner"):
            args = [str(RUNNER)] + rest
        else:
            sys.argv = [mod] + rest
            if str(BACKEND) not in sys.path:
                sys.path.insert(0, str(BACKEND))
            runpy.run_module(mod, run_name="__main__", alter_sys=True)
            return 0
    script = os.path.realpath(args[0])
    sys.argv = [script] + args[1:]
    if script == str(RUNNER):                          # the build runner: already imported, call its main()
        import occ_runner
        occ_runner.main()
        return 0
    sys.path.insert(0, os.path.dirname(script))
    runpy.run_path(script, run_name="__main__")
    return 0


def _close_from(lo: int, keep) -> None:
    """close every fd from ``lo`` on except ``keep`` (one fd, a list of them, or None)"""
    ks = sorted(k for k in ([keep] if isinstance(keep, int) else list(keep or ())) if k is not None and k >= lo)
    for k in ks:
        os.closerange(lo, k)
        lo = k + 1
    os.closerange(lo, 1 << 16)


# ---------------------------------------------------------------------------------------------------------------------
# sessions: one program built round after round (watch mode, the viewer) keeps its last round in memory
# ---------------------------------------------------------------------------------------------------------------------
# A job whose env has STUDIO_WARM_SESSION=<id> calls handoff() once its program has run: the job forks a child that
# leaves the job (its own process group, the client's pipes closed) and becomes the session's HOLDER, a small server on
# the session's own socket, with that round's program state in memory (reactive.py's statement cache: the next round
# re-runs only what the edit changed). The next round's client connects to the holder, which forks the job from
# itself, exactly as the server does (own group, rlimits, env, cwd; killed on cancel without touching the holder); that
# job hands off in turn, and the old holder retires once its job has ended. A round killed before its handoff leaves the
# holder as it was. No holder (first round, idle exit, a crash): the job goes to the server and starts the session.
SESSION: Dict[str, object] = {}
SESSION_IDLE_S = float(os.environ.get("STUDIO_WARM_SESSION_IDLE_S", "900"))
DRAIN_S = 2.0                                          # a finished job's output still in flight, at most this long
if str(HERE) not in sys.path:                          # (machine.py sits beside this file: started as a server or as
    sys.path.insert(0, str(HERE))                      #  -m occ_services.warm_runner it was not importable, the server
#   never started and every warm round fell back to the cold path unnoticed - Dec 10)
import machine                                         # noqa: E402
MAX_SESSIONS = int(os.environ.get("STUDIO_WARM_MAX_SESSIONS", "0")) or max(4, int(machine.ram_gb() / 4))
HOLDER_INH: List[Optional[int]] = [None]


def session_path(key: str, sid: str) -> Path:
    return _sock_dir() / f"s{key}_{hashlib.sha1(sid.encode()).hexdigest()[:12]}.sock"


def handoff() -> bool:
    """in a session's job, after its program ran: fork the session's next holder (keeps this process's memory as it is
    now). Returns in the job; never returns in the holder. False: not a session job, or OCC's thread pool may have
    threads (a forked holder's next build would wait on them for ever)."""
    if not SESSION or SESSION.get("done"):
        return False
    SESSION["done"] = True
    try:
        from kinematics import fork_safe
        if not fork_safe():
            return False
    except Exception:                                  # noqa: BLE001
        return False
    try:
        sys.stdout.flush()
        sys.stderr.flush()
    except Exception:                                  # noqa: BLE001
        pass
    r, w = os.pipe()                                   # the holder says when it listens: the job replies only then,
    pid = os.fork()                                    # so the client's next round finds the new holder (not none,
    if pid != 0:                                       # not the last one, which it retires at that moment)
        os.close(w)
        try:
            import select
            select.select([r], [], [], 2.0)
        finally:
            os.close(r)
        return True
    try:
        os.close(r)
        _become_holder(dict(SESSION), w)
    finally:
        os._exit(0)


def _become_holder(s: dict, ready_fd: Optional[int] = None) -> None:
    os.setpgid(0, 0)                                   # out of the job's group: cancelling the job leaves it
    sp = Path(str(s["path"]))
    keep = s.get("lsock_fd")
    devnull = os.open(os.devnull, os.O_RDWR)
    logfd = os.open(str(sp.with_suffix(".log")), os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
    os.dup2(devnull, 0)
    os.dup2(logfd, 1)
    os.dup2(logfd, 2)
    _close_from(3, [keep, ready_fd])                   # the client's connection and pipes, the job's files
    sys.stdin = open(0, "r", closefd=False)
    sys.stdout = open(1, "w", closefd=False, buffering=1)
    sys.stderr = open(2, "w", closefd=False, buffering=1)
    HOLDER_INH[0] = s.get("inherited_mb")              # (it keeps the job's limits: its jobs ask for the same)
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP, signal.SIGPIPE):
        signal.signal(sig, signal.SIG_DFL)
    if keep is None:
        lsock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        tmp = _addr(sp) + f".{os.getpid()}"
        lsock.bind(tmp)
        os.chmod(tmp, 0o600)
        lsock.listen(16)
        os.replace(tmp, _addr(sp))
    else:
        lsock = socket.socket(fileno=keep)
    lsock.setblocking(False)
    _claim(sp, str(s["sid"]))                          # the session is this holder's now; the last one retires
    if ready_fd is not None:
        try:
            os.write(ready_fd, b"1")
            os.close(ready_fd)
        except OSError:
            pass
    try:                                               # what has a disk tier need not be held between rounds
        import occ_runner
        c = occ_runner._MEMO.get("cache")
        if isinstance(c, dict):
            c.clear()
        occ_runner._MEMO["hits"] = 0                   # (its history guard counts this process's memo hits)
        occ_runner._release_before_checks()
    except Exception:                                  # noqa: BLE001
        pass
    _holder_loop(lsock, sp, str(s["sid"]))


def _ours(pid: int) -> bool:
    """is ``pid`` a warm server / session holder of this user (its command line runs warm_runner.py)? A holder that
    died leaves its pid in its record; another process may have it now, and SIGUSR1's default action ends a process"""
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return b"warm_runner.py" in f.read()
    except FileNotFoundError:
        return False
    except OSError:
        pass
    try:
        import psutil
        p = psutil.Process(pid)
        return any("warm_runner.py" in a for a in p.cmdline()) and (not hasattr(os, "getuid") or
                                                                   p.uids().real == os.getuid())
    except Exception:                                  # noqa: BLE001
        return False


_RETIRED = [False]


def _claim(sp: Path, sid: str) -> None:
    """write this holder into the session's record and tell the last one to retire (finish its job, take no more)"""
    signal.signal(signal.SIGUSR1, lambda *_: _RETIRED.__setitem__(0, True))
    js = sp.with_suffix(".json")
    try:
        prev = int(json.loads(js.read_text()).get("pid", 0))
    except Exception:                                  # noqa: BLE001
        prev = 0
    me = os.getpid()
    tmp = js.with_suffix(f".{me}.tmp")
    tmp.write_text(json.dumps({"pid": me, "sid": sid, "started": time.time(), "session": True}))
    os.replace(tmp, js)
    if prev and prev != me and _ours(prev):
        try:
            os.kill(prev, signal.SIGUSR1)
        except OSError:
            pass


def _holder_loop(lsock: socket.socket, sp: Path, sid: str) -> None:
    js = sp.with_suffix(".json")
    me = os.getpid()
    live = []                                          # at most STUDIO_WARM_MAX_SESSIONS programs held at once:
    for other in _sock_dir().glob("s*.json"):          # the longest-idle others retire (each holds a program's
        try:                                           # state, up to a few GB)
            st = json.loads(other.read_text())
            if other != js and st.get("pid") and st["pid"] != me:
                if not _ours(int(st["pid"])):
                    continue
                live.append((float(st.get("started", 0)), int(st["pid"])))
        except Exception:                              # noqa: BLE001
            pass
    for _t, pid in sorted(live)[:max(0, len(live) + 1 - MAX_SESSIONS)]:
        try:
            os.kill(pid, signal.SIGUSR1)
        except OSError:
            pass
    retired = _RETIRED
    signal.signal(signal.SIGTERM, lambda *_: retired.__setitem__(0, True))
    print(f"{time.strftime('%H:%M:%S')} [{me}] holding session {sid}", flush=True)
    sel = selectors.DefaultSelector()
    sel.register(lsock, selectors.EVENT_READ)
    jobs: Dict[int, Tuple[socket.socket, float]] = {}
    last = time.time()
    n = 0
    while True:
        if retired[0] and lsock is not None:
            sel.unregister(lsock)
            lsock.close()
            lsock = None
        if lsock is not None:
            for _k, _ in sel.select(timeout=0.05):
                try:
                    conn, _a = lsock.accept()
                except (BlockingIOError, InterruptedError):
                    continue
                try:
                    conn.setblocking(True)
                    conn.settimeout(10)
                    _msg, fds, _f, _ad = socket.recv_fds(conn, 1, 3)
                    req = _recv_msg(conn)
                    conn.settimeout(None)
                    if req.get("op") == "ping":
                        _send_msg(conn, {"ok": True, "pid": me, "sid": sid, "session": True, "jobs": len(jobs),
                                         "served": n})
                        conn.close()
                        continue
                    if len(fds) != 3 or retired[0]:
                        for fd in fds:
                            os.close(fd)
                        raise ValueError("not taking jobs")
                    req["session_path"] = str(sp)
                    sys.stdout.flush()
                    pid = os.fork()
                    if pid == 0:
                        _worker(conn, lsock, fds, req, None, keep_fd=lsock.fileno())
                    for fd in fds:
                        os.close(fd)
                    n += 1
                    jobs[pid] = (conn, time.time())
                    _send_msg(conn, {"pid": pid})
                except Exception:                      # noqa: BLE001
                    try:
                        conn.close()
                    except Exception:                  # noqa: BLE001
                        pass
        else:
            time.sleep(0.05)
        while jobs:
            try:
                pid, status = os.waitpid(-1, os.WNOHANG)
            except ChildProcessError:
                break
            if pid == 0:
                break
            if pid not in jobs:
                continue
            conn, ts = jobs.pop(pid)
            rc = -os.WTERMSIG(status) if os.WIFSIGNALED(status) else os.WEXITSTATUS(status)
            _kill_leftovers(pid)
            try:
                _send_msg(conn, {"returncode": rc})
            except Exception:                          # noqa: BLE001
                pass
            conn.close()
            print(f"{time.strftime('%H:%M:%S')} [{me}] job {pid} rc {rc} in {time.time() - ts:.1f} s", flush=True)
            last = time.time()
        for pid in list(jobs):                         # a client that went away: its job goes too
            try:
                if jobs[pid][0].recv(1, socket.MSG_DONTWAIT | socket.MSG_PEEK) == b"":
                    os.killpg(pid, signal.SIGKILL)
            except (BlockingIOError, InterruptedError):
                pass
            except OSError:
                pass
        if not jobs and (retired[0] or time.time() - last > SESSION_IDLE_S or not sp.parent.exists()):
            break
    try:                                               # the session's socket goes with its last holder
        if int(json.loads(js.read_text()).get("pid", 0)) == me:
            os.unlink(_addr(sp))
            js.unlink()
    except Exception:                                  # noqa: BLE001
        pass


def serve(sock_path: str, key: str) -> None:
    sys.modules.setdefault("warm_runner", sys.modules[__name__])     # (run as a script: jobs import it by name)
    sp = Path(sock_path)
    sp.parent.mkdir(parents=True, exist_ok=True)
    logf = open(sp.with_suffix(".log"), "a", buffering=1)

    def log(msg):
        logf.write(f"{time.strftime('%H:%M:%S')} [{os.getpid()}] {msg}\n")

    if str(HERE) not in sys.path:                      # what the cold runner sees: occ_services first (pcad, ...)
        sys.path.insert(0, str(HERE))
    if str(BACKEND) not in sys.path:
        sys.path.insert(1, str(BACKEND))
    os.chdir(str(BACKEND))
    t0 = time.time()
    learned_file = sp.parent / "learned.json"         # module names, shared by every server (any version)
    extra = []
    try:
        extra = json.loads(learned_file.read_text())
    except Exception:                                  # noqa: BLE001
        pass
    got = _preload(list(COLD_BASE), log)              # what a cold runner has imported before its job's first line
    BASE_MB[0] = _vm_mb()
    got += _preload(list(PRELOAD) + list(extra), log)
    log(f"preloaded {len(got)} modules ({len(sys.modules)} in all) in {time.time() - t0:.1f} s, threads {_threads()}, "
        f"{_vm_mb():.0f} MB")
    try:
        os.unlink(_addr(sp))
    except FileNotFoundError:
        pass
    lsock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    lsock.bind(_addr(sp))                              # (a short path: a long HOME / cache directory is fine)
    os.chmod(_addr(sp), 0o600)
    lsock.listen(64)
    lsock.setblocking(False)
    try:
        sp.with_suffix(".starting").unlink()           # (listening: the clients' "a server is starting" marker goes)
    except OSError:
        pass
    _retire_others(key)
    sel = selectors.DefaultSelector()
    sel.register(lsock, selectors.EVENT_READ)
    jobs: Dict[int, Tuple[socket.socket, str, float]] = {}
    learned = set(extra)
    last = time.time()
    last_prune = 0.0
    n_jobs = 0

    def _term(*_):                                      # graceful: stop taking jobs, finish the running ones
        try:
            os.unlink(_addr(sp))
        except OSError:
            pass
    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGINT, _term)
    info = {"pid": os.getpid(), "key": key, "started": time.time(), "preloaded": len(sys.modules)}
    sp.with_suffix(".json").write_text(json.dumps(info))
    import warnings
    warnings.filterwarnings("ignore", category=DeprecationWarning)   # (3.12+: fork with library threads)
    while True:
        for k, _ in sel.select(timeout=0.05):
            try:
                conn, _a = lsock.accept()
            except BlockingIOError:
                continue
            try:
                conn.setblocking(True)
                conn.settimeout(10)
                _msg, fds, _f, _ad = socket.recv_fds(conn, 1, 3)
                req = _recv_msg(conn)
                conn.settimeout(None)
                if req.get("op") == "ping":
                    _send_msg(conn, {"ok": True, **info, "jobs": len(jobs), "served": n_jobs})
                    conn.close()
                    continue
                if len(fds) != 3:
                    raise ValueError("expected 3 fds")
                learn_path = str(sp.with_suffix(f".learn.{n_jobs}"))
                _sid = (req.get("env") or {}).get("STUDIO_WARM_SESSION")
                if _sid:
                    req["session_path"] = str(session_path(key, _sid))
                sys.stdout.flush()
                sys.stderr.flush()
                pid = os.fork()
                if pid == 0:
                    _worker(conn, lsock, fds, req, learn_path)
                for fd in fds:
                    os.close(fd)
                n_jobs += 1
                jobs[pid] = (conn, learn_path, time.time())
                _send_msg(conn, {"pid": pid})
            except Exception as e:                     # noqa: BLE001
                if not isinstance(e, ConnectionError):     # (a bare connect + close is a client's probe)
                    log(f"bad request: {type(e).__name__}: {e}")
                try:
                    conn.close()
                except Exception:                      # noqa: BLE001
                    pass
        while jobs:                                    # reap finished workers, report their status
            try:
                pid, status = os.waitpid(-1, os.WNOHANG)
            except ChildProcessError:
                break
            if pid == 0:
                break
            conn, learn_path, ts = jobs.pop(pid, (None, None, 0))
            rc = -os.WTERMSIG(status) if os.WIFSIGNALED(status) else os.WEXITSTATUS(status)
            _kill_leftovers(pid)
            if conn is not None:
                try:
                    _send_msg(conn, {"returncode": rc})
                except Exception:                      # noqa: BLE001
                    pass
                conn.close()
            log(f"job {pid} rc {rc} in {time.time() - ts:.1f} s")
            last = time.time()
            if learn_path and os.path.exists(learn_path):
                try:
                    new = [n for n in json.loads(Path(learn_path).read_text()) if n not in sys.modules]
                    os.unlink(learn_path)
                except Exception:                      # noqa: BLE001
                    new = []
                if new and _vm_mb() > MAX_VM_MB:      # a worker inherits the server's address space, and the
                    log(f"not learning {len(new)} modules: the server is at {_vm_mb():.0f} MB")   # job's cap counts it
                    new = []
                if new:
                    got = _preload(sorted(new), log)
                    learned |= set(got)
                    try:
                        try:
                            learned |= set(json.loads(learned_file.read_text()))
                        except Exception:              # noqa: BLE001
                            pass
                        tmp = learned_file.with_suffix(f".{os.getpid()}.tmp")
                        tmp.write_text(json.dumps(sorted(learned)))
                        os.replace(tmp, learned_file)
                    except OSError:
                        pass
                    if got:
                        log(f"learned {len(got)} modules, threads {_threads()}")
        for pid in list(jobs):                         # a client that went away: its job goes too
            conn = jobs[pid][0]
            try:
                if conn.recv(1, socket.MSG_DONTWAIT | socket.MSG_PEEK) == b"":
                    os.killpg(pid, signal.SIGKILL)
            except (BlockingIOError, InterruptedError):
                pass
            except OSError:
                pass
        if not jobs and time.time() - last > 60 and time.time() - last_prune > 600:
            last_prune = time.time()                   # the incremental cache kept under its size, between builds
            try:
                import incr_cache
                n = incr_cache.prune()
                if n:
                    log(f"pruned {n} cache files")
            except Exception as e:                     # noqa: BLE001
                log(f"prune: {e}")
        if not jobs and time.time() - last > IDLE_S:
            log("idle: exiting")
            break
        if not os.path.exists(_addr(sp)) or not sp.parent.exists():    # removed (stop, or its directory gone:
            # a test's temporary one): finish the running jobs, then go
            if not jobs:
                break
    try:
        if os.path.exists(_addr(sp)):
            os.unlink(_addr(sp))
        sp.with_suffix(".json").unlink()
    except OSError:
        pass
    for pid in jobs:
        try:
            os.killpg(pid, signal.SIGKILL)
        except OSError:
            pass


# ---------------------------------------------------------------------------------------------------------------------
# client
# ---------------------------------------------------------------------------------------------------------------------

def _memguard():
    try:
        from . import memguard                         # (the client: imported as occ_services.warm_runner)
    except ImportError:
        import memguard                                # (the server: run as a script, occ_services on the path)
    return memguard


def enabled() -> bool:
    return hasattr(socket, "send_fds") and hasattr(os, "fork")   # (no STUDIO_WARM=0 switch: always warm - Dec 10)


def _connect(sp: Path, timeout: float = 5.0) -> Optional[socket.socket]:
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect(_addr(sp))
        return s
    except OSError:
        s.close()
        return None


def ensure_server(env: Optional[Dict[str, str]] = None, wait_s: Optional[float] = None) -> Optional[Path]:
    """the socket of a running server for this harness version and environment, or None. With none running, one is
    started in the background (unless one is already starting) and this call does NOT wait for it by default: the
    caller runs its build cold now and the next one finds the server (a server's start costs about what a cold build's
    imports cost, and one that fails to come up must never hold a build). ``wait_s`` / STUDIO_WARM_START_WAIT_S: wait
    up to that long for it instead (tests)."""
    env = dict(os.environ if env is None else env)
    if wait_s is None:
        try:
            wait_s = float(env.get("STUDIO_WARM_START_WAIT_S", "0") or 0)
        except ValueError:
            wait_s = 0.0
    key = server_key(env)
    sp = _sock_path(key)
    s = _connect(sp, 2.0)
    if s is not None:
        s.close()
        return sp
    _sock_dir().mkdir(parents=True, exist_ok=True)
    import fcntl
    import subprocess
    marker = sp.with_suffix(".starting")               # a server is starting: its pid and when (stale after 120 s)
    with open(_sock_dir() / f"w{key}.lock", "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)                 # (held for the check and the spawn only, never for the wait)
        s = _connect(sp, 2.0)
        if s is not None:
            s.close()
            return sp
        starting = False
        try:
            pid, t0 = json.loads(marker.read_text())
            os.kill(int(pid), 0)
            starting = time.time() - float(t0) < 120.0
        except Exception:                              # noqa: BLE001
            starting = False
        if not starting:
            log = open(sp.with_suffix(".log"), "a")
            p = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "serve", str(sp), key],
                                 cwd=str(BACKEND),
                                 env=_memguard().fork_env(env),    # (macOS: its forks need OBJC_DISABLE_INITIALIZE_FORK_SAFETY)
                                 stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
                                 close_fds=True)
            log.close()
            try:
                marker.write_text(json.dumps([p.pid, time.time()]))
            except OSError:
                pass
    t = time.time()
    while time.time() - t < wait_s:
        s = _connect(sp, 2.0)
        if s is not None:
            s.close()
            _retire_others(key)
            return sp
        time.sleep(0.05)
    return None


def _retire_others(key: str) -> None:
    """servers of other harness versions with no job running: asked to go (they would idle out anyway, each holding
    ~0.5 GB). One still in use finishes its jobs first; a client that needs it again starts it again."""
    for st in status():
        if st.get("key") != key and not st.get("jobs"):
            try:
                os.kill(int(st["pid"]), signal.SIGTERM)
            except OSError:
                pass


STALL_S = float(os.environ.get("STUDIO_WARM_STALL_S", "180"))   # no CPU for this long: a stuck job (0 = never)


class Stalled(RuntimeError):
    """a warm job that stopped making progress (its process tree used no CPU for STALL_S): killed"""


class WarmProcess:
    """A job in a warm worker, with the subprocess interface the callers use: communicate(input) ->
    (stdout, stderr), returncode, kill(). Its stdin / stdout / stderr are pipes of this process."""

    def __init__(self, argv: List[str], cwd: Optional[str] = None, env: Optional[Dict[str, str]] = None,
                 stdout_fd: Optional[int] = None, stderr_fd: Optional[int] = None, use_session: bool = True):
        env = dict(os.environ if env is None else env)
        self.session = False
        sid = env.get("STUDIO_WARM_SESSION")
        if sid and use_session:                        # (use_session=False: a job that runs no program itself)                                        # a session's holder, if it is there and takes the job
            try:
                self._start(session_path(server_key(env), sid), argv, cwd, env, stdout_fd, stderr_fd, 2.0)
                self.session = True
                return
            except Exception:                          # noqa: BLE001
                try:
                    self.sock.close()
                except Exception:                      # noqa: BLE001
                    pass
        sp = ensure_server(env)
        if sp is None:
            raise RuntimeError("warm runner: no server")
        self._start(sp, argv, cwd, env, stdout_fd, stderr_fd, 10.0)

    def _start(self, sp, argv, cwd, env, stdout_fd, stderr_fd, timeout) -> None:
        self.sock = _connect(sp, timeout)
        if self.sock is None:
            raise RuntimeError("warm runner: cannot connect")
        self.returncode: Optional[int] = None
        r0, w0 = os.pipe()
        ours = [w0]
        if stdout_fd is None:
            r1, w1 = os.pipe()
            ours.append(r1)
        else:
            r1, w1 = None, stdout_fd
        if stderr_fd is None:
            r2, w2 = os.pipe()
            ours.append(r2)
        else:
            r2, w2 = None, stderr_fd
        try:
            socket.send_fds(self.sock, [b"F"], [r0, w1, w2])
            _send_msg(self.sock, {"op": "run", "argv": list(argv), "cwd": cwd or os.getcwd(), "env": env})
            self.pid = int(_recv_msg(self.sock)["pid"])
        except Exception:
            for fd in ours:
                os.close(fd)
            raise
        finally:
            os.close(r0)
            if r1 is not None:
                os.close(w1)
            if r2 is not None:
                os.close(w2)
        self._stdin, self._stdout, self._stderr = w0, r1, r2

    def kill(self) -> None:
        try:
            os.killpg(self.pid, signal.SIGKILL)
        except OSError:
            try:
                os.kill(self.pid, signal.SIGKILL)
            except OSError:
                pass

    def communicate(self, input: bytes = b"", timeout: Optional[float] = None) -> Tuple[bytes, bytes]:
        """write input, read stdout / stderr to their end, then the exit status. On timeout: kill, TimeoutError.
        A job whose process tree uses no CPU for STALL_S (a deadlock): kill, Stalled (the caller runs it cold)."""
        import threading
        deadline = None if timeout is None else time.time() + timeout
        stall = _memguard().Stall(self.pid, STALL_S)

        def feed():
            try:
                if input:
                    _write_all(self._stdin, input)
            except OSError:
                pass
            finally:
                try:
                    os.close(self._stdin)
                except OSError:
                    pass
        th = threading.Thread(target=feed, daemon=True)
        th.start()
        bufs = {}
        sel = selectors.DefaultSelector()
        for fd in (self._stdout, self._stderr):
            if fd is not None:
                os.set_blocking(fd, False)
                sel.register(fd, selectors.EVENT_READ)
                bufs[fd] = []
        sel.register(self.sock, selectors.EVENT_READ)
        open_fds = set(bufs)
        status = None
        t_status = None
        t_gone = None
        try:
            while open_fds or status is None:
                if status is None and _gone(self.pid):
                    # the worker is dead and no status came (its server died with it): a process it left behind that
                    # holds its pipes (pcad's spawned edge-break pool) must not hold this build for ever (seen: a
                    # quick round waited 14 min on a dead worker)
                    t_gone = t_gone or time.time()
                    if time.time() - t_gone > DRAIN_S:
                        status, t_status = {"returncode": -signal.SIGKILL, "lost": True}, time.time()
                        break
                if status is not None and open_fds and time.time() - t_status > DRAIN_S:
                    break                              # the job has exited (its parent reaped it): a process it
                                                       # left behind that still holds its pipes (a spawned pool
                                                       # worker) must not hold the build (seen: the viewer, 420 s)
                left = None if deadline is None else deadline - time.time()
                if left is not None and left <= 0:
                    self.kill()
                    raise TimeoutError
                if status is None and stall.poll():
                    self.kill()
                    raise Stalled(f"the warm job made no progress for {STALL_S:.0f} s (no CPU used): stopped")
                for k, _ in sel.select(timeout=0.5 if left is None else min(0.5, left)):
                    if k.fileobj is self.sock:
                        try:
                            status = _recv_msg(self.sock)
                        except (ConnectionError, OSError, ValueError):
                            status = {"returncode": -signal.SIGKILL, "lost": True}
                        t_status = time.time()
                        sel.unregister(self.sock)
                        continue
                    fd = k.fileobj
                    try:
                        chunk = os.read(fd, 1 << 20)
                    except BlockingIOError:
                        continue
                    if chunk:
                        bufs[fd].append(chunk)
                    else:
                        sel.unregister(fd)
                        open_fds.discard(fd)
                if status is not None and open_fds and status.get("lost"):
                    break
        finally:
            sel.close()
            for fd in bufs:
                try:
                    os.close(fd)
                except OSError:
                    pass
            self.sock.close()
        self.returncode = int(status.get("returncode", -signal.SIGKILL))
        get = lambda fd: b"".join(bufs.get(fd, [])) if fd is not None else b""
        return get(self._stdout), get(self._stderr)


def _gone(pid: int) -> bool:
    """the worker is no more: reaped, or a zombie nobody reaps (its server died)"""
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return True
    except OSError:
        return False
    try:
        import psutil
        return psutil.Process(pid).status() == psutil.STATUS_ZOMBIE
    except Exception:                                  # noqa: BLE001
        return False


def _write_all(fd: int, data: bytes) -> None:
    view = memoryview(data)
    while view:
        n = os.write(fd, view)
        view = view[n:]


def run(argv: List[str], input: bytes = b"", cwd: Optional[str] = None, env: Optional[Dict[str, str]] = None,
        timeout: Optional[float] = None, rss_cap: Optional[int] = None,
        _started: Optional[dict] = None) -> Tuple[int, bytes, bytes]:
    """(returncode, stdout, stderr) of argv run in a warm worker; TimeoutError (the job killed) after ``timeout``.
    ``rss_cap``: the job's memory cap, for the RSS guard where the address-space cap is not enforced (memguard)"""
    p = WarmProcess(argv, cwd=cwd, env=env)
    if _started is not None:                           # (run_async: the job, to kill it when the caller cancels)
        _started["p"] = p
        if _started.get("cancelled"):
            p.kill()
    g = _memguard().start(p.pid, rss_cap, p.kill)
    try:
        so, se = p.communicate(input, timeout=timeout)
    finally:
        if g is not None:
            g.stop()
    return p.returncode, so, se + (g.message() if g is not None else b"")


async def run_async(argv: List[str], input: bytes = b"", cwd: Optional[str] = None,
                    env: Optional[Dict[str, str]] = None, timeout: Optional[float] = None,
                    rss_cap: Optional[int] = None, started: Optional[dict] = None) -> Tuple[int, bytes, bytes]:
    """``started``: a dict that gets the job as "p" once it runs (its pid, kill()), for the caller's own guards"""
    import asyncio
    started = {} if started is None else started
    try:
        return await asyncio.to_thread(run, argv, input, cwd, env, timeout, rss_cap, started)
    except asyncio.CancelledError:                     # the caller gave up (a newer edit, a client gone): the job
        started["cancelled"] = True                    # stops now, not at its end (the thread then returns at once)
        if started.get("p") is not None:
            started["p"].kill()
        raise


def status() -> List[dict]:
    out = []
    for js in sorted(_sock_dir().glob("w*.json")):
        sp = js.with_suffix(".sock")
        s = _connect(sp, 1.0)
        if s is None:
            continue
        try:
            socket.send_fds(s, [b"P"], [])
            _send_msg(s, {"op": "ping"})
            out.append({"sock": str(sp), **_recv_msg(s)})
        except Exception:                              # noqa: BLE001
            pass
        finally:
            s.close()
    return out


def stop_all() -> int:
    """stop every server of this socket directory, and every session holder (they finish a running job first)"""
    n = 0
    for st in status():
        try:
            os.kill(int(st["pid"]), signal.SIGTERM)
            n += 1
        except OSError:
            pass
    for js in sorted(_sock_dir().glob("s*.json")):
        try:
            pid = int(json.loads(js.read_text())["pid"])
            if _ours(pid):
                os.kill(pid, signal.SIGTERM)
                n += 1
        except Exception:                              # noqa: BLE001
            pass
    try:                                               # and the warm SolidCraft servers (scraft.daemon)
        import scraft
        n += scraft.stop_daemons()
    except Exception:                                  # noqa: BLE001
        pass
    return n


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "serve":
        serve(a[1], a[2])
    elif a and a[0] == "stop":
        print(f"stopped {stop_all()} server(s)")
    else:
        print(json.dumps(status(), indent=1))
