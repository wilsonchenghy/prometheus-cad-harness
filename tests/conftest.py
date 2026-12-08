"""The suite runs over the cores (pytest-xdist, `-n auto` in pytest.ini): as many workers as this machine holds, its
cores limited by its memory at ~1.5 GB a worker (CAD tests hold a kernel and meshes), so a bigger machine runs it
faster and a small one does not swap. A file's tests stay on one worker (--dist loadfile: they share fixtures and
SolidCraft servers)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))


def pytest_xdist_auto_num_workers(config):
    from machine import workers
    return workers(1.5)
