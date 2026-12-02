"""
The blend seed: the example designs' pcad.blend_union results, shipped with the harness, so that a new user's
first build of an example design does not compute them (the leader arm: ~27 s of a ~35 s cold program run).

    python -m cad_bench.cache_seed build [prog.py ...]   # (re)build the seed from the example designs (default below)
    python -m cad_bench.cache_seed status                # what it holds, for which library versions

A seed entry is the file pcad's own blend cache would write (keyed by the blend's operands' geometry, its radius and
pcad._BLEND_VERSION), gzipped, plus the build123d / OCP versions it was built with: pcad uses it only on a miss in the
user's cache and only with the same versions (else it computes, as without a seed), copying it into the user's cache
first, so a seed hit is read exactly as the user's own entry would be. A change to the blend code (a new
_BLEND_VERSION) or to an example design only makes entries miss: rebuild then.
"""
from __future__ import annotations

import glob
import gzip
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
SEED = BACKEND / "cad_bench" / "cache_seed" / "blend"
# the designs a new user is likely to open first that use pcad.blend_union: the check matrix's and the quality
# bench's (cad_bench/check_matrix.json, quality_bench.json), the quickstart's phone stand, the viewer's start page
DESIGNS = ["cad_bench/projects/humanoid_arm_7dof.py", "cad_bench/projects/led_task_lamp.py",
           "cad_bench/projects/sports_bottle.py"]
BUDGET_BYTES = 20 * 1024 ** 2                  # what the seed may take in the repository


def build(progs) -> int:
    import build123d
    import OCP
    with tempfile.TemporaryDirectory() as d:
        env = {**os.environ, "PROMETHEUS_CAD_CACHE": os.path.join(d, "blend"), "PROMETHEUS_CAD_SEED": os.path.join(d, "none"),
               "STUDIO_WARM": "0", "PROMETHEUS_INCR": "0"}
        for prog in progs:                             # a quick round each: the program and its MOTION poses' blends
            r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", prog, os.path.join(d, "out", Path(prog).stem),
                                "--no-render", "--no-view"], cwd=str(BACKEND), env=env, stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL)
            if r.returncode not in (0, 2, 3):          # (0 / 3 clean, 2 feedback: the build ran)
                print(f"cache_seed: {prog} failed (exit {r.returncode})", file=sys.stderr)
                return 1
        if SEED.exists():
            shutil.rmtree(SEED)
        SEED.mkdir(parents=True)
        n = 0
        for f in glob.glob(os.path.join(d, "blend", "*", "*.brep")):
            h = os.path.basename(f)[:-5]
            with open(f, "rb") as fi, gzip.GzipFile(SEED / f"{h}.brep.gz", "wb", mtime=0) as fo:
                shutil.copyfileobj(fi, fo)
            j = f[:-5] + ".json"
            if os.path.exists(j):
                shutil.copyfile(j, SEED / f"{h}.json")
            n += 1
        (SEED / "manifest.json").write_text(json.dumps({
            "versions": [getattr(build123d, "__version__", ""), getattr(OCP, "__version__", "")],
            "designs": list(progs), "entries": n}, indent=1))
    size = sum(p.stat().st_size for p in SEED.glob("*"))
    print(f"cache_seed: {n} blends from {len(progs)} design(s) -> {SEED}: {size / 1024 ** 2:.1f} MB"
          + (" (over the budget!)" if size > BUDGET_BYTES else ""))
    return 0 if size <= BUDGET_BYTES else 1


def check() -> tuple:
    """(entries, matches): how many blends the seed holds, and whether it was built with this build123d / OCP (else
    pcad never uses it: a miss, then the user's machine computes)"""
    m = SEED / "manifest.json"
    if not m.exists():
        return 0, False
    try:
        import build123d
        import OCP
        man = json.loads(m.read_text())
        return int(man.get("entries", 0)), man.get("versions") == [getattr(build123d, "__version__", ""),
                                                                   getattr(OCP, "__version__", "")]
    except Exception:                                  # noqa: BLE001
        return 0, False


def status() -> int:
    m = SEED / "manifest.json"
    if not m.exists():
        print("cache_seed: none")
        return 0
    man = json.loads(m.read_text())
    size = sum(p.stat().st_size for p in SEED.glob("*"))
    print(json.dumps({**man, "bytes": size}, indent=1))
    return 0


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "build":
        sys.exit(build(a[1:] or DESIGNS))
    sys.exit(status())
