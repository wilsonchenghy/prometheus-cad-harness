"""
Memory guard for build jobs where the address-space cap is not enforced (macOS ignores RLIMIT_AS): a runaway program
would swap the machine instead of failing at STUDIO_QUICK_MEM_GB / STUDIO_FULL_MEM_GB.

The launcher (studio.build: the warm worker and the cold subprocess) starts a Guard on the job's pid with the job's
``mem_bytes``. It polls the resident size of every process in the job's tree (the runner, its MOTION and check forks)
every 0.5 s and kills the job when one of them goes over the cap: per process, as RLIMIT_AS applies (a fork's
copy-on-write pages are counted in every process that maps them, so a sum over the tree would kill good builds).
The killed job's stderr then carries ``MESSAGE``, a MemoryError line, so studio reports it as it reports a job that
ran out of memory under the cap ("it ran out of memory").

On by default only where RLIMIT_AS is not enforced (macOS); STUDIO_RSS_GUARD=1 forces it on (tests), 0 off. Linux
behaviour is unchanged by default. Readers, best first: psutil, /proc, none (then the guard does nothing).
"""
from __future__ import annotations

import os
import sys
import threading
from typing import Callable, Dict, List, Optional

INTERVAL_S = 0.5
MESSAGE = ("\nMemoryError: a process of this build went over its memory cap ({rss:.1f} GB resident, cap {cap:.1f} GB: "
           "STUDIO_QUICK_MEM_GB / STUDIO_FULL_MEM_GB); stopped by the RSS guard\n")


def enabled() -> bool:
    v = os.environ.get("STUDIO_RSS_GUARD")
    if v is not None:
        return v == "1"
    return sys.platform == "darwin"


def _tree_psutil(pid: int) -> Optional[Dict[int, int]]:
    try:
        import psutil
    except ImportError:
        return None
    try:
        p = psutil.Process(pid)
        procs = [p] + p.children(recursive=True)
    except Exception:                                    # noqa: BLE001  (gone)
        return {}
    out = {}
    try:
        sid = os.getsid(pid)
    except OSError:
        sid = None
    for q in procs:
        try:
            if sid is not None and q.pid != pid and os.getsid(q.pid) != sid:
                continue                                 # a detached helper (start_new_session: the SolidCraft paint
            out[q.pid] = int(q.memory_info().rss)        # of the design copy and the app it opens) is not the build's
        except Exception:                                # noqa: BLE001
            pass
    return out


def _tree_proc(pid: int) -> Optional[Dict[int, int]]:
    if not os.path.isdir("/proc"):
        return None
    out, todo = {}, [pid]
    page = os.sysconf("SC_PAGE_SIZE") if hasattr(os, "sysconf") else 4096
    while todo:
        q = todo.pop()
        try:
            with open(f"/proc/{q}/statm") as f:
                out[q] = int(f.read().split()[1]) * page
            for t in os.listdir(f"/proc/{q}/task"):
                with open(f"/proc/{q}/task/{t}/children") as f:
                    todo += [int(x) for x in f.read().split()]
        except (OSError, ValueError):
            pass
    return out


def tree_rss(pid: int) -> Dict[int, int]:
    """resident bytes of each process in ``pid``'s tree ({} if there is no way to read them)"""
    for reader in (_tree_psutil, _tree_proc):
        r = reader(pid)
        if r is not None:
            return r
    return {}


class Guard:
    """kill(pid tree) once any process of it is resident above ``cap_bytes``; ``tripped``: the size that did it"""

    def __init__(self, pid: int, cap_bytes: int, kill: Callable[[], None],
                 reader: Optional[Callable[[int], Dict[int, int]]] = None, interval: float = INTERVAL_S):
        self.pid, self.cap, self.kill, self.reader, self.interval = pid, int(cap_bytes), kill, reader, interval
        self.tripped: Optional[int] = None
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def _run(self) -> None:
        while not self._stop.wait(self.interval):
            try:
                sizes = (self.reader or tree_rss)(self.pid)
            except Exception:                            # noqa: BLE001
                continue
            big = max(sizes.values(), default=0)
            if big > self.cap:
                self.tripped = big
                try:
                    self.kill()
                except Exception:                        # noqa: BLE001
                    pass
                return

    def stop(self) -> None:
        self._stop.set()

    def message(self) -> bytes:
        if self.tripped is None:
            return b""
        return MESSAGE.format(rss=self.tripped / 1024 ** 3, cap=self.cap / 1024 ** 3).encode()


def tree_cpu_s(pid: int) -> Optional[float]:
    """CPU seconds used so far by ``pid``'s tree (each process's own and its reaped children's), None if unreadable"""
    try:
        import psutil
        try:
            p = psutil.Process(pid)
            procs = [p] + p.children(recursive=True)
        except Exception:                                # noqa: BLE001  (gone)
            return None
        tot = 0.0
        for q in procs:
            try:
                t = q.cpu_times()
                tot += t.user + t.system + getattr(t, "children_user", 0.0) + getattr(t, "children_system", 0.0)
            except Exception:                            # noqa: BLE001
                pass
        return tot
    except ImportError:
        pass
    if not os.path.isdir("/proc"):
        return None
    tick = float(os.sysconf("SC_CLK_TCK")) if hasattr(os, "sysconf") else 100.0
    tot, todo, seen = 0.0, [pid], 0
    while todo:
        q = todo.pop()
        try:
            with open(f"/proc/{q}/stat") as f:
                fields = f.read().rsplit(")", 1)[1].split()
            tot += sum(int(x) for x in fields[11:15]) / tick     # utime stime cutime cstime
            seen += 1
            for t in os.listdir(f"/proc/{q}/task"):
                with open(f"/proc/{q}/task/{t}/children") as f:
                    todo += [int(x) for x in f.read().split()]
        except (OSError, ValueError, IndexError):
            pass
    return tot if seen else None


class Stall:
    """``pid``'s tree has used (almost) no CPU for ``stall_s``: a deadlock (a forked child stuck on a lock another
    thread held at the fork; seen: a warm build that exported its parts, then waited for ever with the CPUs idle).
    ``poll()`` -> True once stalled; call it as often as convenient (it samples every few seconds)."""

    def __init__(self, pid: int, stall_s: float, min_cpu_s: float = 0.05):
        import time
        self.pid, self.stall_s, self.min_cpu_s = pid, stall_s, min_cpu_s
        self.step = max(0.5, min(5.0, stall_s / 6.0))
        self.last_t = self.t_cpu = time.time()
        self.cpu = tree_cpu_s(pid)

    def poll(self) -> bool:
        import time
        now = time.time()
        if self.stall_s <= 0 or now - self.last_t < self.step:
            return False
        self.last_t = now
        c = tree_cpu_s(self.pid)
        if c is None:                                    # unreadable (or gone): never call it stalled
            self.t_cpu = now
            return False
        if self.cpu is None or c - self.cpu >= self.min_cpu_s:
            self.cpu, self.t_cpu = c, now
            return False
        return now - self.t_cpu >= self.stall_s


def start(pid: int, cap_bytes: Optional[int], kill: Callable[[], None]) -> Optional[Guard]:
    """a Guard when it is on and there is a cap, else None"""
    if not cap_bytes or not enabled():
        return None
    return Guard(pid, cap_bytes, kill)


def fork_env(env: Dict[str, str]) -> Dict[str, str]:
    """a launch environment for a process that forks after loading libraries: on macOS, the Objective-C runtime
    aborts such a child unless OBJC_DISABLE_INITIALIZE_FORK_SAFETY is set when the process starts"""
    if sys.platform == "darwin":
        env = dict(env)
        env.setdefault("OBJC_DISABLE_INITIALIZE_FORK_SAFETY", "YES")
    return env


MAX_SCALE = 8.0


def design_scale(n_parts: int, n_poses: int) -> float:
    """how much more work a design is than the one the build budget (STUDIO_BUILD_TIMEOUT) was set for: every check
    walks the parts, MOTION and the joint sweep rebuild them per pose. 1 up to 80 parts and 24 poses, then in
    proportion (a 190-part quadruped: 2.4), at most MAX_SCALE."""
    s = max(1.0, n_parts / 80.0) * max(1.0, n_poses / 24.0)
    return round(min(MAX_SCALE, s), 2)


class Budget:
    """The build's guard, measured in CPU time: a thread that kills the job (``kill``) when its process tree has used
    more than ``cpu_s`` x the design's scale of CPU seconds, or (a crawl, not a runaway) the wall clock passes
    ``wall_factor`` times that. The design's scale is read from the runner's "program" event (``events_path``: its
    parts and poses) once the program has run. A busy machine slows a round's wall clock, not its CPU seconds: the old
    wall-clock limit killed big full tiers that were working."""

    def __init__(self, pid_fn: Callable[[], Optional[int]], kill: Callable[[], None], cpu_s: float,
                 events_path: Optional[str] = None, wall_factor: float = 3.0, poll_s: float = 2.0):
        import threading
        import time
        self.pid_fn, self.kill, self.cpu_s, self.events_path = pid_fn, kill, float(cpu_s), events_path
        self.wall_factor, self.poll_s = wall_factor, poll_s
        self.scale, self.tripped, self.used = 1.0, None, 0.0
        self.t0 = time.time()
        self._pos = 0
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def _read_scale(self) -> None:
        if not self.events_path:
            return
        try:
            with open(self.events_path) as f:
                f.seek(self._pos)
                data = f.read()
        except OSError:
            return
        data = data[:data.rfind("\n") + 1]
        self._pos += len(data)
        import json
        for ln in data.splitlines():
            if '"program"' not in ln:
                continue
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if r.get("event") == "program" and r.get("scale"):
                self.scale = max(1.0, float(r["scale"]))

    def limit_s(self) -> float:
        return self.cpu_s * self.scale

    def _run(self) -> None:
        import time
        base = None
        while not self._stop.wait(self.poll_s):
            pid = self.pid_fn()
            if pid is None:
                continue
            self._read_scale()
            c = tree_cpu_s(pid)
            if c is not None:
                base = c if base is None else base
                self.used = max(self.used, c - base) if base <= c else self.used
            wall = time.time() - self.t0
            if self.used > self.limit_s():
                self.tripped = f"{self.used:.0f} s of CPU (the limit for this design: {self.limit_s():.0f} s)"
            elif wall > self.limit_s() * self.wall_factor:
                self.tripped = (f"{wall:.0f} s of wall time ({self.wall_factor:g} x the design's CPU limit of "
                                f"{self.limit_s():.0f} s) with only {self.used:.0f} s of CPU: the machine is too busy")
            if self.tripped:
                try:
                    self.kill()
                except Exception:                        # noqa: BLE001
                    pass
                return

    def stop(self) -> None:
        self._stop.set()
