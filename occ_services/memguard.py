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
    for q in procs:
        try:
            out[q.pid] = int(q.memory_info().rss)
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
