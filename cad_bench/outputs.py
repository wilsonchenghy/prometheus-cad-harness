"""
Every output the harness makes of a design, in one command: what plain Prometheus and SolidCraft + Prometheus mode
both owe a finished design.

    python -m cad_bench.outputs program.py out_dir [--full] [--only round,drawings,...] [--skip pbr,orbit]
                                 [--size 900] [--spp 48] [--orbit-frames 24] [--json]

Runs, each timed and each failure recorded instead of stopping the rest:
  round      a build round (cad_bench.agent_build.run_round): model.step / .stl / .glb, every part's STEP + GLB,
             render.png, views.png, views_color.png, closeups.png, exploded.png, schematic.png (ELECTRICAL)
  drawings   the drawing set (cad_bench.drawing_set): part sheets with sections, assembly sheets, BOM, drawings.pdf
  fab        the manufacturing pack (cad_bench.fab_pack): print/*.stl, cut/*.dxf, make/*.step, assembly.step.xz, bom.csv
  pbr        a studio still (cad_bench.pbr_render), pbr.png
  orbit      a turntable (pbr_render --orbit) stitched to orbit.mp4 by ffmpeg (orbit.gif without it)
  exploded   the PBR exploded view (pbr_render --explode), exploded_pbr.png
  assembly   the step-by-step assembly animation from ASSEMBLY (occ_services.assembly_anim), assembly.mp4 / .gif
  motion     the MOTION parameters animated (cad_bench.motion_anim), motion.gif (programs with MOTION)
  mjcf       the MuJoCo model (cad_bench.export_mjcf) loaded and stepped in mujoco (programs with JOINTS)
  urdf       the URDF (cad_bench.export_urdf) loaded and stepped in mujoco (programs with JOINTS)
and writes out_dir/outputs.json: {output: {"ok", "files", "seconds", "error"}}, printing a table. Exit code 0 when
every output that applies to the program came out. A bare .sc design runs through the program scraft.program writes.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))
os.environ.setdefault("PROMETHEUS_NO_VIEW", "1")

ALL = ("round", "drawings", "fab", "pbr", "orbit", "exploded", "assembly", "motion", "mjcf", "urdf")


def _program(prog: str) -> dict:
    """the program's namespace (parts and declarations), run once here"""
    src = os.environ.get("STUDIO_PROGRAM_FILE") or prog
    sys.path.insert(0, str(Path(src).resolve().parent))
    ns: dict = {"__name__": "__outputs__", "__file__": src}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(Path(prog).read_text(), src, "exec"), ns)
    return ns


def _declares(code: str, name: str) -> bool:
    return re.search(rf"^{name}\s*=", code, re.M) is not None


def _files(d: Path, names) -> list:
    return [str(d / n) for n in names if (d / n).exists() and (d / n).stat().st_size > 0]


def _video(frames_glob: str, out: Path, fps: int = 24) -> Path:
    """frames (a %03d pattern) to an .mp4 through ffmpeg, else a .gif"""
    if shutil.which("ffmpeg"):
        mp4 = out.with_suffix(".mp4")
        r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", frames_glob,
                            "-pix_fmt", "yuv420p", "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", str(mp4)],
                           capture_output=True, text=True)
        if r.returncode == 0 and mp4.exists():
            return mp4
    from PIL import Image
    import glob
    files = sorted(glob.glob(re.sub(r"%0\dd", "*", frames_glob)))
    ims = [Image.open(f).convert("P", palette=Image.ADAPTIVE) for f in files]
    gif = out.with_suffix(".gif")
    ims[0].save(gif, save_all=True, append_images=ims[1:], duration=int(1000 / fps), loop=0)
    return gif


def run(prog: str, out: Path, only=None, skip=(), full: bool = False, size: int = 900, spp: int = 48,
        orbit_frames: int = 24) -> dict:
    if str(prog).endswith(".sc"):
        import scraft
        prog = scraft.program(prog)
    out.mkdir(parents=True, exist_ok=True)
    code = Path(prog).read_text()
    stem = Path(prog).stem
    want = [o for o in (only or ALL) if o not in set(skip)]
    report: dict = {}
    ns = None

    def step(name, fn, applies: bool = True, why: str = ""):
        if name not in want:
            return
        if not applies:
            report[name] = {"ok": None, "skipped": why}
            return
        t = time.time()
        try:
            with contextlib.redirect_stdout(sys.stderr):
                files = fn()
            report[name] = {"ok": bool(files), "files": files, "seconds": round(time.time() - t, 1)}
            if not files:
                report[name]["error"] = "nothing written"
        except Exception as e:                                      # noqa: BLE001
            import traceback
            report[name] = {"ok": False, "seconds": round(time.time() - t, 1), "error": f"{type(e).__name__}: {e}",
                            "traceback": traceback.format_exc()[-1500:]}
        r = report[name]
        print(f"[outputs] {name:10s} {'ok' if r.get('ok') else 'FAILED'} {r.get('seconds', 0)} s"
              + (f"  {r['error']}" if r.get("error") else ""), file=sys.stderr, flush=True)

    def _round():
        from cad_bench.agent_build import run_round
        summary, rc = run_round(prog, str(out), drawings=False, render=True, quick=not full)
        (out / "round.json").write_text(json.dumps(summary, indent=1, default=str))
        if not summary.get("ok"):
            raise RuntimeError(summary.get("error") or "build failed")
        got = _files(out, ("model.step", "model.stl", "model.glb", "render.png", "views.png", "views_color.png",
                           "closeups.png", "exploded.png", "schematic.png", "drawing.png", "drawing.pdf"))
        for must in ("model.step", "model.stl", "model.glb", "render.png"):
            if str(out / must) not in got:
                raise RuntimeError(f"{must} missing after the round")
        if _declares(code, "ELECTRICAL") and str(out / "schematic.png") not in got:
            raise RuntimeError("ELECTRICAL declared but no schematic.png")
        n_parts = len(summary.get("parts") or [])
        if n_parts > 1 and str(out / "exploded.png") not in got:
            raise RuntimeError("an assembly without exploded.png")
        return got
    step("round", _round)

    def _drawings():
        from cad_bench.drawing_set import build_set
        idx = build_set(prog, out / "drawings", stem)
        got = [idx["pdf"]] + [s["png"] for s in idx["sheets"] if s.get("png")]
        kinds = {s["kind"] for s in idx["sheets"]}
        if "assembly" not in kinds:
            raise RuntimeError("no assembly sheet")
        if not idx.get("parts_list"):
            raise RuntimeError("no parts list (BOM)")
        return [f for f in got if Path(f).exists()]
    step("drawings", _drawings)

    def _fab():
        from cad_bench.fab_pack import pack
        rep = pack(prog, str(out / "fab"))
        got = _files(out / "fab", ("bom.csv", "README.md", "assembly.step.xz"))
        got += [str(p) for sub in ("print", "cut", "make") for p in sorted((out / "fab" / sub).glob("*")) if p.is_file()]
        if str(out / "fab" / "bom.csv") not in got:
            raise RuntimeError("no bom.csv")
        (out / "fab" / "pack.json").write_text(json.dumps(rep, indent=1, default=str))
        return got
    step("fab", _fab)

    def _pbr():
        from cad_bench.pbr_render import render
        r = render(code, str(out / "pbr.png"), size=size, spp=spp)
        return [r["png"]] if Path(r["png"]).exists() else []
    step("pbr", _pbr)

    def _orbit():
        from cad_bench.pbr_render import render
        (out / "orbit").mkdir(exist_ok=True)
        r = render(code, str(out / "orbit" / "%03d.png"), size=size, spp=spp, orbit=orbit_frames)
        frames = [f for f in r["png"] if Path(f).exists()]
        if len(frames) < orbit_frames:
            raise RuntimeError(f"{len(frames)} of {orbit_frames} frames")
        return [str(_video(str(out / "orbit" / "%03d.png"), out / "orbit.mp4"))]
    step("orbit", _orbit)

    def _exploded():
        from cad_bench.pbr_render import render
        r = render(code, str(out / "exploded_pbr.png"), size=size, spp=spp, explode=1.0)
        return [r["png"]] if Path(r["png"]).exists() else []
    nonlocal_ns = {}

    def _ns():
        if not nonlocal_ns:
            nonlocal_ns["ns"] = _program(prog)
        return nonlocal_ns["ns"]
    many = len((_ns().get("parts") or {})) > 1 if any(k in want for k in ("exploded", "assembly")) else False
    step("exploded", _exploded, applies=many, why="one part")

    def _assembly():
        from assembly_anim import assembly_animation
        n = _ns()
        parts = list((n.get("parts") or {}).items())
        order = n.get("ASSEMBLY") or [p for p, _ in parts]
        gif = out / "assembly.gif"
        assembly_animation(parts, order, n.get("PURCHASED") or [], str(gif), size=min(size, 640))
        got = [str(p) for p in (out / "assembly.mp4", gif) if p.exists()]
        if not got:
            raise RuntimeError("no animation written")
        return got
    step("assembly", _assembly, applies=many, why="one part")

    def _motion():
        from cad_bench.motion_anim import main as motion_main
        gif = out / "motion.gif"
        motion_main([prog, str(gif), "--frames", "12", "--size", str(min(size, 560))])
        return [str(gif)] if gif.exists() else []
    step("motion", _motion, applies=_declares(code, "MOTION"), why="no MOTION")

    jointed = _declares(code, "JOINTS")

    def _mjcf():
        from cad_bench.export_mjcf import check, export
        rep = export(prog, out / "mjcf")
        rep["mujoco"] = check(rep["xml"])
        (out / "mjcf" / "export.json").write_text(json.dumps(rep, indent=1))
        if not rep["mujoco"].get("finite"):
            raise RuntimeError("the simulation diverged")
        return [rep["xml"]] + [str(p) for p in sorted((out / "mjcf" / "meshes").glob("*.stl"))]
    step("mjcf", _mjcf, applies=jointed, why="no JOINTS")

    def _urdf():
        from cad_bench.export_urdf import check, export
        rep = export(prog, out / "urdf")
        rep["mujoco"] = check(rep["urdf"])
        (out / "urdf" / "export.json").write_text(json.dumps(rep, indent=1))
        if not rep["mujoco"].get("finite"):
            raise RuntimeError("the simulation diverged")
        return [rep["urdf"]] + [str(p) for p in sorted((out / "urdf" / "meshes").glob("*.stl"))]
    step("urdf", _urdf, applies=jointed, why="no JOINTS")

    (out / "outputs.json").write_text(json.dumps({"program": str(prog), "outputs": report}, indent=1))
    return report


def table(report: dict) -> str:
    rows = ["| output | result | s | files |", "|---|---|---|---|"]
    for k, r in report.items():
        res = "skipped: " + r["skipped"] if r.get("ok") is None else ("ok" if r["ok"] else "FAILED: " + str(r.get("error", ""))[:80])
        rows.append(f"| {k} | {res} | {r.get('seconds', '')} | {len(r.get('files') or [])} |")
    return "\n".join(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--full", action="store_true", help="the round at the full tier (default quick)")
    ap.add_argument("--only", default="", help="comma list of outputs to make (default all)")
    ap.add_argument("--skip", default="", help="comma list of outputs to leave out")
    ap.add_argument("--size", type=int, default=900, help="PBR image size (px)")
    ap.add_argument("--spp", type=int, default=48, help="PBR samples per pixel")
    ap.add_argument("--orbit-frames", type=int, default=24)
    ap.add_argument("--json", action="store_true", help="print the JSON report instead of the table")
    a = ap.parse_args(argv)
    rep = run(a.program, Path(a.out), only=[x for x in a.only.split(",") if x] or None,
              skip=[x for x in a.skip.split(",") if x], full=a.full, size=a.size, spp=a.spp, orbit_frames=a.orbit_frames)
    print(json.dumps(rep, indent=1) if a.json else table(rep))
    return 0 if all(r.get("ok") in (True, None) for r in rep.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
