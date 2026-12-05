"""
Is this machine ready for the CAD harness? Checks each piece a design round needs and says what is missing and how to
get it. Run from the repository root in the venv:

    python -m cad_bench.doctor            # exit 0: everything a round needs works (optional pieces may be missing)
    python -m cad_bench.doctor --quick    # skip the slow probes (the kernel boolean, the render, the browser)
    python -m cad_bench.doctor --prewarm  # then build the example designs once (look tier, ~1 min): fills the blend
                                          # and part caches, so a new user's first build of them is seconds, not ~50 s;
                                          # and fetch the catalogue boards' real models (boards.detail) once

Required: Python >= 3.10, build123d + the OCCT kernel (a boolean and a STEP export actually run), manifold3d (the fast
mesh checks), trimesh, numpy / scipy / shapely / rtree / scikit-fem (the checks), psutil where /proc is missing (macOS). Optional: Mitsuba 3 + OIDN (studio
renders), a Chromium for Playwright (viewer screenshots), pytest (tests), ANTHROPIC_API_KEY
(generation; never printed). Nothing here changes the machine.
"""
from __future__ import annotations

import importlib
import os
import sys
import time
from pathlib import Path

OK, WARN, FAIL = "ok", "missing (optional)", "MISSING"
INSTALL = "pip install -r requirements.txt   (from the repository root)"


def _ver(mod):
    return getattr(mod, "__version__", None) or getattr(mod, "VERSION", None) or ""


def _imp(name):
    try:
        m = importlib.import_module(name)
        return m, None
    except Exception as e:                                       # noqa: BLE001
        return None, f"{type(e).__name__}: {e}"


def checks(quick=False):
    out = []                                                     # (status, item, detail, fix)

    def add(st, item, detail="", fix=""):
        out.append((st, item, detail, fix))

    v = sys.version_info
    add(OK if v >= (3, 10) else FAIL, "python", f"{v.major}.{v.minor}.{v.micro} ({sys.executable})",
        "" if v >= (3, 10) else "use Python 3.10 or newer")
    in_venv = sys.prefix != getattr(sys, "base_prefix", sys.prefix)
    add(OK if in_venv else WARN, "virtual env", sys.prefix if in_venv else "not in a venv",
        "" if in_venv else "python3 -m venv .venv && source .venv/bin/activate")

    te, err = _imp("typing_extensions")
    te_ok = te is not None and hasattr(te, "sentinel")
    b, berr = _imp("build123d")
    if b is None:
        fix = INSTALL
        if not te_ok:
            fix += "  (typing_extensions too old for build123d: re-run it in ONE command, as above)"
        add(FAIL, "build123d (CAD kernel)", berr, fix)
    else:
        detail = f"build123d {_ver(b)}"
        try:
            import importlib.metadata as md
            detail += f", OCP {md.version('cadquery-ocp')}"
        except Exception:                                # noqa: BLE001
            pass
        if quick:
            add(OK, "build123d (CAD kernel)", detail)
        else:
            try:
                import tempfile
                t = time.time()
                s = b.Box(20, 20, 10) - b.Cylinder(4, 10)
                vol = s.volume
                with tempfile.TemporaryDirectory() as d:
                    b.export_step(s, os.path.join(d, "t.step"))
                    ok = os.path.getsize(os.path.join(d, "t.step")) > 0
                good = ok and abs(vol - (4000 - 3.14159265 * 16 * 10)) < 1
                add(OK if good else FAIL, "build123d (CAD kernel)",
                    detail + f"; boolean + STEP export {time.time() - t:.2f} s" + ("" if good else f", volume {vol:.1f}?"))
            except Exception as e:                       # noqa: BLE001
                add(FAIL, "build123d (CAD kernel)", f"{detail}; a boolean failed: {e}", INSTALL)

    for name, item, req in [("manifold3d", "manifold3d (fast mesh checks)", True), ("trimesh", "trimesh", True),
                            ("numpy", "numpy", True), ("scipy", "scipy", True), ("shapely", "shapely", True),
                            ("rtree", "rtree (CNC / print check)", True), ("skfem", "scikit-fem (FEA)", True),
                            ("pyamg", "pyamg (fast FEA solver)", False),
                            ("pypardiso", "pypardiso (FEA direct solve, x86: 4-5x pyamg)", False),
                            ("skimage", "scikit-image (sdfloft)", True)]:
        m, e = _imp(name)
        add(OK if m else (FAIL if req else WARN), item, _ver(m) if m else e, "" if m else INSTALL)

    ps, e = _imp("psutil")                               # (required where /proc is missing: CPU / memory of workers)
    add(OK if ps else (FAIL if not os.path.exists("/proc/self/stat") else WARN), "psutil (worker CPU / memory)",
        _ver(ps) if ps else e, "" if ps else INSTALL)

    nb, e = _imp("numba")                                # (the rasterizer / AO kernels: a render phase of seconds, not minutes)
    add(OK if nb else WARN, "numba (render kernels)", _ver(nb) if nb else e + "; renders fall back to numpy, 10-50x slower",
        "" if nb else INSTALL)

    mi, e = _imp("mitsuba")
    if mi is None:
        add(WARN, "mitsuba (studio renders)", e, INSTALL)
    else:
        vs = [x for x in ("llvm_ad_rgb", "scalar_rgb") if x in mi.variants()]
        add(OK if vs else WARN, "mitsuba (studio renders)", f"{_ver(mi)}, variants {', '.join(vs) or 'none usable'}",
            "" if vs else "the llvm variant needs libLLVM (apt install llvm)")
    oi, e = _imp("pyoidn")
    add(OK if oi else WARN, "pyoidn (render denoiser)", "" if oi else e, "" if oi else INSTALL)

    pw, e = _imp("playwright")
    if pw is None:
        add(WARN, "playwright (viewer screenshots)", e, INSTALL)
    elif quick:
        add(OK, "playwright (viewer screenshots)", "installed; browser not probed (--quick)")
    else:
        try:
            from playwright.sync_api import sync_playwright
            exe = "/opt/pw-browsers/chromium"
            with sync_playwright() as p:
                br = p.chromium.launch(executable_path=exe) if os.path.exists(exe) else p.chromium.launch()
                ver = br.version
                br.close()
            add(OK, "playwright (viewer screenshots)", f"Chromium {ver}")
        except Exception as e:                           # noqa: BLE001
            add(WARN, "playwright (viewer screenshots)", str(e).splitlines()[0][:120],
                "python -m playwright install chromium")

    for name, item, fix in [("pytest", "pytest (tests)", INSTALL)]:
        m, e = _imp(name)
        add(OK if m else WARN, item, _ver(m) if m else e, "" if m else fix)

    import shutil                                        # (a full disk hangs a round silently: the caches, versions)
    try:
        cache = Path(os.path.expanduser("~/.cache"))
        free = shutil.disk_usage(cache if cache.exists() else Path.home()).free / 1024 ** 3
        add(OK if free >= 2 else WARN, "free disk (caches, versions)", f"{free:.1f} GB",
            "" if free >= 2 else "free some space: a round needs ~1 GB of caches and outputs; "
            "python -m occ_services.incr_cache clear empties the incremental cache")
    except OSError:
        pass

    if sys.platform == "darwin":                         # (kinematics.fork_safe: no fork once manifold3d is loaded)
        add(WARN, "forked speed-ups (MOTION poses, warm sessions)", "off on macOS: rounds re-run the whole program",
            "none yet: manifold3d's TBB pool kills a forked child on macOS; Linux runs them")

    key = bool(os.environ.get("ANTHROPIC_API_KEY"))
    env_file = Path(__file__).resolve().parents[1] / ".env"
    if not key and env_file.exists():
        key = any(l.strip().startswith("ANTHROPIC_API_KEY=") and len(l.split("=", 1)[1].strip().strip('"')) > 8
                  for l in env_file.read_text(errors="ignore").splitlines())
    add(OK if key else WARN, "ANTHROPIC_API_KEY (AI generation)", "set" if key else "not set (building and checking "
        "your own programs works without it)", "" if key else "put ANTHROPIC_API_KEY=... in .env")
    try:                                                         # the shipped blend seed (cad_bench/cache_seed)
        from cad_bench import cache_seed
        n, match = cache_seed.check()
        add(OK if n and match else WARN, "blend seed",
            f"{n} entries, matches this build123d/OCP: {'yes' if match else 'no'}",
            "" if n and match else "python -m cad_bench.cache_seed build   (a new user's first build of the example "
                                   "designs then skips their blends)")
    except Exception as e:                                       # noqa: BLE001
        add(WARN, "blend seed", f"unreadable ({type(e).__name__})")
    return out


PREWARM = ["cad_bench/projects/phone_stand.py", "cad_bench/projects/humanoid_arm_7dof.py"]


def prewarm() -> int:
    """build the example designs once, look tier, into a temporary folder (the caches are what is kept)"""
    import subprocess
    import tempfile
    backend = Path(__file__).resolve().parents[1]
    bad = 0
    with tempfile.TemporaryDirectory() as d:
        for prog in PREWARM:
            t = time.time()
            r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", prog, os.path.join(d, Path(prog).stem),
                                "--look"], cwd=str(backend), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            ok = r.returncode in (0, 4)                  # (4 = the look tier: nothing checked, as intended)
            bad += not ok
            print(f"[{'  ok  ' if ok else ' FAIL '}] prewarm {prog}  {time.time() - t:.1f} s"
                  + ("" if ok else f" (exit {r.returncode})"))
    sys.path.insert(0, str(backend / "occ_services"))   # the catalogue's real models (boards.detail): fetched and
    import boards                                        # read once, kept as BREP + colours (seconds after this)
    t = time.time()
    have = [m for m in boards.CATALOG if boards.detail(m) is not None]
    print(f"[  ok  ] prewarm catalogue models: {len(have)} ({', '.join(have)})  {time.time() - t:.1f} s")
    return 1 if bad else 0


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    res = checks(quick="--quick" in argv)
    w = max(len(r[1]) for r in res)
    for st, item, detail, fix in res:
        mark = {"ok": "  ok  ", FAIL: " FAIL ", WARN: "  --  "}[st]
        print(f"[{mark}] {item:<{w}}  {detail}")
        if fix:
            print(f"         {'':<{w}}  fix: {fix}")
    bad = [r for r in res if r[0] == FAIL]
    print()
    print("Ready: a design round will run." if not bad else f"Not ready: {len(bad)} required piece(s) missing (FAIL above).")
    if bad:
        return 1
    if "--prewarm" in argv:
        return prewarm()
    return 0


if __name__ == "__main__":
    sys.exit(main())
