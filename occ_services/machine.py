"""What this machine (or container) has, for every limit that should follow it (Dec 8: limits sized for the 16 GB
cloud containers held a person's own bigger machine back): cores, memory, and a worker count from both."""
from __future__ import annotations

import os


def cores() -> int:
    try:
        return len(os.sched_getaffinity(0))
    except Exception:                                      # noqa: BLE001  (macOS)
        return os.cpu_count() or 1


def ram_gb() -> float:
    """physical memory, or the container's cgroup limit where that is less; 0 when unknown"""
    try:
        gb = os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 2 ** 30
    except (ValueError, OSError, AttributeError):
        gb = 0.0
    for f in ("/sys/fs/cgroup/memory.max", "/sys/fs/cgroup/memory/memory.limit_in_bytes"):
        try:
            v = open(f).read().strip()
            if v.isdigit() and int(v) < 2 ** 60:
                gb = min(gb or 1e9, int(v) / 2 ** 30)
        except OSError:
            pass
    return gb


def workers(gb_each: float, n: int = 0, spare: int = 0) -> int:
    """processes to run at once: the cores (less ``spare``), no more than memory holds at ``gb_each`` apiece (half
    the machine for the jobs), no more than ``n`` tasks when given"""
    k = max(1, cores() - spare)
    g = ram_gb()
    if g:
        k = min(k, max(1, int(g * 0.5 / gb_each)))
    return max(1, min(k, n) if n else k)
