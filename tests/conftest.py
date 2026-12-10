"""The suite runs over the cores (pytest-xdist, `-n auto` in pytest.ini): as many workers as this machine holds, its
cores limited by its memory at ~1.5 GB a worker (CAD tests hold a kernel and meshes), so a bigger machine runs it
faster and a small one does not swap. A file's tests stay on one worker (--dist loadfile: they share fixtures and
SolidCraft servers)."""
import os
os.environ.setdefault("PROMETHEUS_LOOK_GATE", "0")   # (tests run checked rounds directly; agents sign off the look first)
os.environ.setdefault("SC_MONOLITHIC", "1")   # (test fixtures hold many parts in one design on purpose; agents' designs
#   are refused: tests/test_monolithic.py)
os.environ.setdefault("SC_UNIONS", "1")       # (fixtures fuse drawn bodies on purpose; agents' designs model features)
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))


def pytest_xdist_auto_num_workers(config):
    from machine import workers
    return workers(1.5)


# the everyday run is the fast tier: the tests that take 2 s or more (tests/slow_tests.txt, from --durations) are left
# for `pytest --all` - before a push. The whole suite was ~6 min; the fast tier is under a minute (Dec 9)
def pytest_addoption(parser):
    parser.addoption("--all", action="store_true", default=False, help="also run the slow tests (slow_tests.txt)")


def pytest_collection_modifyitems(config, items):
    if config.getoption("--all"):
        return
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        slow = {l.strip() for l in open(os.path.join(here, "slow_tests.txt")) if l.strip() and not l.startswith("#")}
    except OSError:
        return
    keep, drop = [], []
    for it in items:
        nid = it.nodeid if it.nodeid.startswith("tests/") else "tests/" + it.nodeid
        (drop if nid in slow or it.nodeid in slow else keep).append(it)
    if drop:
        config.hook.pytest_deselected(items=drop)
        items[:] = keep
