"""
The DRAFT loop: a whole multi-module design (a suit: helmet, chest, arms, legs...) looked at in about a minute a round,
nothing checked. For the rough draft, when the overall look and direction matter and every round should be short.

    python -m cad_bench.draft scene.py out_dir [--ref=photo.png] [--views=front,iso | "x,y,z;x,y,z"] [--size=700] [--clip=z0,z1 (a close-up of that band)]
                                               [--jobs=4] [--only=arm_mk7.py] [--log="what changed"]
                                               [--stale=chest_mk7.py,... | --stale=*] [--anim=VAR=0,20,40]
                                               [--orbit=24 (a turntable GIF, out/orbit.gif, from the same meshes)]

scene.py lists the modules:  DRAFT = [("helmet_mk7.py", "h_", False, []), ("chest_mk7.py", "c_", False,
["arm_mk7.py"]), ("arm_mk7.py", "a_", True, []), ...]  as (program, prefix, mirrored about XZ for the other side,
extra files whose change also rebuilds it); paths relative to scene.py. Each module runs with STUDIO_LOOK=1 (it skips
its mechanism) in its own process, in parallel, and its parts are meshed once and kept as meshes (out of the way in
~/.cache/prometheus_draft), keyed by the module's file, its extra files and the shared library files. A round
rebuilds only the modules you changed, then shades every mesh (subd.look) next to the reference: out_dir/draft.png.
Exit 4: looked at, nothing checked. Run the quick tier (agent_build) once the owner likes the look.

With --ref the reference photo leads the sheet with the design's front outline drawn on it (registered by height:
cad_bench.silhouette), and the front widths at the scene's WIDTH_STATIONS ([(label, z mm, "max" | u)]) are reported
against the reference's. --log="TLDR" makes the round a numbered ITERATION for the owner: the sheet saved as
<ITER_DIR>/iter_NNN.png and an entry (number, time, git commit, the TLDR, the widths) appended to the scene's
ITER_LOG markdown (paths relative to scene.py; ITER_FIRST the first number, default 1), so between visits they see
what changed from iteration 10 to 20 at a glance. CAMERA = (distance mm, eye height mm) in the scene compares
through the photo's perspective (a close camera enlarges what is near it; cad_bench.silhouette.fit_camera finds it). Parts named "wearer*" (or in a module's IMPORTED) are shaded dark
(the undersuit in the reveals) and left out of the outline.

RECOLOR = {"#b3121f": "#c9ccd2", "*": "#c9ccd2"} in the scene repaints its modules' colours (old hex -> new hex, "*"
every other colour; wearer parts kept): one suit's modules reused as another's first draft (the Mk II's chrome from
the Mk VII's plates) before any geometry changes; RECOLOR_ONLY = ["helmet_mk7.py", ...] limits it to those modules
(the new suit's own modules keep their colours: "*" repainted the Mk II's darker steel flanks chrome). --stale=a.py,b.py (or *) shows those modules with their LAST build
when the current one is not cached (a module whose dependency changed, e.g. the chest re-cut by an arm edit: minutes),
so a look round rebuilds only what you edited; rebuild them for real before logging an iteration you rely on.
KEY_ENV = ["FLAPS"] in the scene keys each module's build by those environment variables too: a look pose set on the
command line (FLAPS=40 python -m cad_bench.draft ...) is its own cached build, the closed one kept.
"""
from __future__ import annotations

import concurrent.futures as cf
import contextlib
import hashlib
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))
CACHE = Path(os.environ.get("DRAFT_CACHE", Path.home() / ".cache" / "prometheus_draft"))
SHARED = [ROOT / "occ_services" / f for f in ("pcad.py", "shellpanels.py", "subd.py", "hinges.py", "plates.py")]
DIRS = {"iso": (1.0, -1.0, 0.7), "front": (1.0, 0.0, 0.06), "right": (0.0, -1.0, 0.06), "back": (-1.0, 0.0, 0.06),
        "left": (0.0, 1.0, 0.06), "front34": (1.0, -0.6, 0.15), "top": (0.05, 0.0, 1.0)}


def _key(prog: Path, extra: list, env_keys=()) -> str:
    h = hashlib.sha256()
    files = [prog] + [prog.parent / e for e in extra] + SHARED + sorted(prog.parent.glob("armor.py")) + \
        sorted(prog.parent.glob("plates.py"))
    for f in files:
        if f.exists():
            h.update(f.read_bytes())
    h.update(json.dumps({k: os.environ.get(k) for k in ("CHEST_NO_LINER",)}).encode())
    if env_keys:                                         # (the scene's KEY_ENV: look poses, e.g. FLAPS=40)
        h.update(json.dumps({k: os.environ.get(k) for k in env_keys}).encode())
    return h.hexdigest()[:24]


def _build(prog: str, out: str) -> str:
    """(in a worker) run one module with STUDIO_LOOK=1, mesh its parts, save them: out (.npz) or an error"""
    import numpy as np
    import runpy
    os.environ["STUDIO_LOOK"] = "1"
    os.chdir(Path(prog).parent)
    sys.path.insert(0, str(Path(prog).parent))
    try:
        try:                                             # (runpy.run_path with loops of booleans batched)
            import batchops
            run = batchops.run_path
        except ImportError:
            run = runpy.run_path
        with contextlib.redirect_stdout(sys.stderr):
            g = run(prog, run_name="__main__")
        import subd
        parts = g.get("parts") or {"result": g.get("result")}
        cols = g.get("COLORS") or {}
        imp = set(g.get("IMPORTED") or [])
        arrs, meta = {}, []
        for i, (n, s) in enumerate(parts.items()):
            if s is None:
                continue
            m = subd._trimesh(s, tol=0.5)
            if m is None or not len(m.faces):
                continue
            arrs[f"v{i}"], arrs[f"f{i}"] = np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.int32)
            meta.append((n, i, "#17181b" if (n.startswith("wearer") or n in imp) else cols.get(n)))
        np.savez_compressed(out, meta=json.dumps(meta), **arrs)
        return out
    except Exception:                                            # noqa: BLE001
        import traceback
        return "ERROR " + traceback.format_exc()[-2000:]


def _load(path: Path, prefix: str, mirrored: bool, recolor: dict | None = None):
    import numpy as np
    import trimesh
    z = np.load(path)
    hexrgb = lambda h: tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)) if isinstance(h, str) and h.startswith("#") \
        else (0.62, 0.64, 0.68)
    out = []
    for n, i, c in json.loads(str(z["meta"])):
        if recolor and not n.startswith("wearer"):           # (the scene's RECOLOR: old hex -> new, "*" the rest)
            c = recolor.get(str(c).lower(), recolor.get("*", c))
        v, f = z[f"v{i}"].astype(float), z[f"f{i}"]
        sides = [("r_" if mirrored else "", v, f)]
        if mirrored:
            sides.append(("l_", v * np.array([1.0, -1.0, 1.0]), f[:, ::-1]))
        for sd, vv, ff in sides:
            out.append((prefix + sd + n, trimesh.Trimesh(vv, ff, process=False), hexrgb(c)))
    return out


def _clip(items, z0: float, z1: float):
    """the meshes cut to the band z0 <= z <= z1 (open cuts: the look shades the inside faces dark, as a gap)"""
    import numpy as np
    out = []
    for n, m, c in items:
        lo, hi = m.bounds[:, 2]
        if hi < z0 or lo > z1:
            continue
        if lo < z0:
            m = m.slice_plane((0, 0, z0), (0, 0, 1))
        if hi > z1 and m is not None and len(m.faces):
            m = m.slice_plane((0, 0, z1), (0, 0, -1))
        if m is not None and len(m.faces):
            out.append((n, m, c))
    return out


def _log_iteration(scene_p: Path, ns: dict, sheet, tldr: str, widths: dict):
    """the round as the next numbered iteration: <ITER_DIR>/iter_NNN.png (captioned) and an entry in ITER_LOG"""
    import datetime
    import subprocess
    from PIL import Image, ImageDraw
    log = scene_p.parent / ns.get("ITER_LOG", "ITERATIONS.md")
    d = scene_p.parent / ns.get("ITER_DIR", "iter")
    d.mkdir(parents=True, exist_ok=True)
    prev = [int(f.stem[5:]) for f in d.glob("iter_*.png") if f.stem[5:].isdigit()]
    n = max(prev, default=int(ns.get("ITER_FIRST", 1)) - 1) + 1
    cap = Image.new("RGB", (sheet.width, sheet.height + 40), (236, 238, 241))
    cap.paste(sheet, (0, 40))
    ImageDraw.Draw(cap).text((12, 12), f"iteration {n}   {tldr[:220]}", fill=(30, 30, 30))
    img = d / f"iter_{n:03d}.png"
    cap.save(img)
    tz = datetime.timezone(datetime.timedelta(hours=float(ns.get("ITER_TZ_HOURS", -4))))
    now = datetime.datetime.now(tz)
    commit = subprocess.run(["git", "-C", str(scene_p.parent), "rev-parse", "--short", "HEAD"], capture_output=True,
                            text=True).stdout.strip()
    wtxt = ", ".join(f"{k} {m} (ref {r})" for k, (r, m) in widths.items())
    rel = os.path.relpath(img, log.parent)
    entry = (f"\n## Iteration {n} - {now:%b %d %H:%M} {ns.get('ITER_TZ', 'EDT')} (commit {commit})\n\n{tldr}\n\n"
             + (f"Front widths, mm, design (reference): {wtxt}.\n\n" if wtxt else "") + f"![iteration {n}]({rel})\n")
    with open(log, "a") as f:
        f.write(entry)
    return {"n": n, "image": str(img), "log": str(log)}


def main(scene: str, out: str, ref=None, views=("front", "front34"), size=700, jobs=4, only=None, log=None,
         clip=None, stale=None, orbit=0) -> int:
    import numpy as np
    from PIL import Image
    t0 = time.time()
    scene_p = Path(scene).resolve()
    ns = {}
    exec(compile(scene_p.read_text(), str(scene_p), "exec"), ns)
    os.environ.update({k: str(v) for k, v in (ns.get("ENV") or {}).items()})     # (e.g. a module's quick-look flags)
    recolor = {str(k).lower(): v for k, v in (ns.get("RECOLOR") or {}).items()}
    ref = ref or (str(scene_p.parent / ns["REF"]) if ns.get("REF") else None)    # (the scene's own reference photo)
    mods = [(scene_p.parent / m[0], m[1], m[2], list(m[3]) if len(m) > 3 else []) for m in ns["DRAFT"]]
    if only:
        mods = [m for m in mods if m[0].name in only]
    CACHE.mkdir(parents=True, exist_ok=True)
    todo, paths, timing = [], {}, {}
    for prog, pre, mir, extra in mods:
        p = CACHE / f"{prog.stem}_{_key(prog, extra, ns.get('KEY_ENV') or ())}.npz"
        paths[prog] = p
        if not p.exists() and stale and ("*" in stale or prog.name in stale):    # (a look: its last build will do)
            olds = sorted(CACHE.glob(f"{prog.stem}_*.npz"), key=lambda q: q.stat().st_mtime)
            if olds:
                paths[prog] = olds[-1]
                timing.setdefault("stale", []).append(prog.name)
                continue
        if not p.exists():
            todo.append(prog)
    errors, retry = {}, []
    if todo:
        with cf.ProcessPoolExecutor(max_workers=min(jobs, len(todo))) as ex:
            futs = {ex.submit(_build, str(p), str(paths[p])): p for p in todo}
            for fu in cf.as_completed(futs):
                p = futs[fu]
                try:
                    r = fu.result()
                except Exception:                                # noqa: BLE001  (a worker killed, e.g. out of memory)
                    retry.append(p)
                    continue
                if r.startswith("ERROR"):
                    errors[p.name] = r
        for p in retry:                                          # (alone, one at a time: the heavy ones need the memory)
            with cf.ProcessPoolExecutor(max_workers=1) as ex:
                try:
                    r = ex.submit(_build, str(p), str(paths[p])).result()
                except Exception as e:                           # noqa: BLE001
                    r = f"ERROR worker died: {e}"
            if r.startswith("ERROR"):
                errors[p.name] = r
    timing["build"] = round(time.time() - t0, 1)
    items = []
    for prog, pre, mir, extra in mods:
        if paths[prog].exists():
            rc_only = ns.get("RECOLOR_ONLY")             # (repaint only the borrowed modules, not the new ones)
            items += _load(paths[prog], pre, mir, recolor if rc_only is None or prog.name in rc_only else None)
    if clip:                                             # a close-up: only the band z0..z1 (e.g. a neck's gaps)
        items = _clip(items, *clip)
        ref, log = None, None                            # (a band is not the whole suit: no outline, never logged)
    import subd
    dirs = [DIRS[v] if v in DIRS else tuple(float(x) for x in v.split(",")) for v in views]
    t1 = time.time()
    with contextlib.redirect_stdout(sys.stderr):
        ims = [Image.fromarray((np.clip(subd.look([(m, c) for _, m, c in items], direction=d, size=size), 0, 1) * 255)
                               .astype(np.uint8)) for d in dirs]
    timing["look"] = round(time.time() - t1, 1)
    if orbit:                                    # a turntable: orbit views round the suit from the same meshes
        import math as _m
        el = 0.18
        with contextlib.redirect_stdout(sys.stderr):
            turn = [Image.fromarray((np.clip(subd.look([(m, c) for _, m, c in items], size=size, direction=(
                _m.cos(2 * _m.pi * k / orbit), _m.sin(2 * _m.pi * k / orbit), el)), 0, 1) * 255).astype(np.uint8))
                for k in range(orbit)]
        Path(out).mkdir(parents=True, exist_ok=True)
        turn[0].save(Path(out) / "orbit.gif", save_all=True, append_images=turn[1:], duration=160, loop=0)
        timing["orbit"] = round(time.time() - t1, 1)
    widths = {}
    if ref:
        ref_p = Path(ref) if Path(ref).is_absolute() or Path(ref).exists() else scene_p.parent / ref
        try:
            from cad_bench.silhouette import model_mask, overlay, ref_mask, register, widths_at
            outline = [m for n, m, c in items if not n.split("_", 2)[-1].startswith("wearer") and "wearer" not in n]
            cam = ns.get("CAMERA")                          # (the photo's camera: silhouette.fit_camera)
            M, grid = model_mask(outline, "front", 2.0, camera=tuple(cam) if cam else None)
            R = ref_mask(str(ref_p))
            T = register(R, M, grid, anchor="height")
            ov = Path(out) / "_overlay.png"
            Path(out).mkdir(parents=True, exist_ok=True)
            overlay(str(ref_p), M, grid, T, str(ov))
            r = Image.open(ov).convert("RGB")
            ov.unlink()
            if ns.get("WIDTH_STATIONS"):
                widths = widths_at(R, M, grid, T, ns["WIDTH_STATIONS"])
        except Exception as e:                                   # noqa: BLE001  (no outline: the photo alone)
            print(f"draft: no outline on the reference ({e!r:.120})", file=sys.stderr)
            r = Image.open(ref_p).convert("RGB")
        ims.insert(0, r.resize((max(1, int(r.width * size / r.height)), size)))
    sheet = Image.new("RGB", (sum(i.width for i in ims), size), (215, 219, 224))
    x = 0
    for i in ims:
        sheet.paste(i.convert("RGB"), (x, 0))
        x += i.width
    Path(out).mkdir(parents=True, exist_ok=True)
    sheet.save(Path(out) / "draft.png")
    it = None
    if log and errors:                                   # (a module that did not build is missing from the picture:
        print(f"draft: NOT logged - {', '.join(errors)} failed", file=sys.stderr)   # never log that as an iteration)
    elif log:
        it = _log_iteration(scene_p, ns, sheet, log, widths)
    print(json.dumps({"ok": not errors, "tier": "draft", "checked": False, "image": str(Path(out) / "draft.png"),
                      "rebuilt": [p.name for p in todo], "errors": errors, "n_parts": len(items), "widths": widths,
                      "iteration": it,
                      "timings": timing | {"total": round(time.time() - t0, 1)}}, indent=1))
    return 4 if not errors else 1


def animate(run, out, spec, frame_ms=250.0) -> int:
    """--anim=VAR=v0,v1,...: a look round at each value of a look-pose environment variable (the scene must list it in
    KEY_ENV, so each pose is its own cached build), the sheets played there and back: out/anim.gif (frames in
    out/frame_NN). The suit-up doors and the flaps opening (Mk II, Oct 15) were made this way by hand."""
    from PIL import Image
    var, vals = spec.split("=", 1)
    vals = [v for v in vals.split(",") if v]
    frames, code = [], 0
    for k, v in enumerate(vals):
        os.environ[var] = v
        d = Path(out) / f"frame_{k:02d}"
        code = max(code, run(str(d), None))
        if (d / "draft.png").exists():
            frames.append(Image.open(d / "draft.png").convert("RGB"))
    os.environ.pop(var, None)
    if not frames:
        return 1
    seq = frames + frames[::-1][1:-1]
    hold = [frame_ms * 3 if i in (0, len(frames) - 1) else frame_ms for i in range(len(seq))]
    seq[0].save(Path(out) / "anim.gif", save_all=True, append_images=seq[1:], duration=[int(h) for h in hold], loop=0)
    print(json.dumps({"anim": str(Path(out) / "anim.gif"), "frames": len(frames), "var": var, "values": vals}))
    return code


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opt = lambda k, d=None: next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith(f"--{k}=")), d)
    v = opt("views", "front,front34")

    def _num(x):
        try:
            float(x)
            return True
        except ValueError:
            return False
    one_dir = ";" not in v and len(v.split(",")) == 3 and all(_num(x) for x in v.split(","))   # ("1,-0.5,0.25": one
    views = (v,) if one_dir else tuple(v.split(";" if ";" in v else ","))                     #  direction, not three)
    run = lambda out, log=opt("log"): main(args[0], out, opt("ref"), views, int(opt("size", 700)),
                                           int(opt("jobs", 4)), opt("only", "").split(",") if opt("only") else None,
                                           log, tuple(float(x) for x in opt("clip").split(",")) if opt("clip") else None,
                                           opt("stale").split(",") if opt("stale") else None,
                                           int(opt("orbit", 0)))
    if opt("anim"):
        sys.exit(animate(run, args[1], opt("anim"), float(opt("frame_ms", 250))))
    sys.exit(run(args[1]))
