"""
One-command build + checks for an agent designing through the harness (what Studio does, without the LLM loop).

    python -m cad_bench.agent_build program.py out_dir [--full] [--drawings] [--no-render] [--log=rounds.json] [--view | --no-view]
    (the viewer opens by default, --no-view off; --view: the round shown in the browser viewer, cad_bench.studio_view: one tab per out_dir, reused; feedback drawn
    there is read with python -m cad_bench.studio_view next out_dir)
    python -m cad_bench.agent_build program.py out_dir --look [--ref=photo.png] [--size=420] [--views=iso,front,...]
    [--hide=shell,cover] (leave out parts that cover what you are judging)
    (--views names: iso front right back left top, or directions "x,y,z;x,y,z")

LOOK TIER (--look): iterate the LOOK first, check once it fits. It runs the program in-process with STUDIO_LOOK=1 and
NO checks (no runner, mass, interference, MOTION, joints or PBR render), shades every part from ``parts`` (or
``result``) in a few views with subd.look and writes out_dir/look.png, the reference photo (--ref) at its left at the
same height: seconds to a minute a round, against tens of minutes for the quick tier. A program can honour
STUDIO_LOOK to skip what only the checks need (substructures, posts, hinges, servos, linkages: see
iron_mk/arm_mk7.py, hand_mk7.py). Spam look rounds against the reference until the design reads right, THEN run the
quick tier (and --full before done). Exit code 4: looked at, nothing checked.

A round's first picture: as soon as the runner has exported the geometry (before the checks), out_dir/look.png (the
look tier's five views of the parts as built) is written and its path printed as the round's first line, so a wrong
shape is spotted and edited without waiting for the checks and the review sheets (summary timings.look: seconds to it).
Then each check's verdict as it lands ("check NODE (N s): BLOCK item" / "advise item", at most STREAM_ITEMS lines;
"checks: all N done" after the last; timings.first_check), then the verdict JSON (the first "{" on stdout: no streamed
line has a brace). --no-render prints the verdict alone. With --view the page shows the look and the findings as they
land; an unattended run (no terminal, PROMETHEUS_NO_VIEW) opens no browser tab.

Two tiers. By default a round runs the QUICK tier: build, mass, interference, MOTION, joints (capped sweep), stance,
bolts, CNC/print, form checks, renders; it skips the slow whole-model audits (feature audit, screw access, STRUCTURE
FEA), which roughly halves a round. --full runs everything: do it once the quick tier is clean, and before calling a
design done (exit code 3 = quick tier clean, full tier not run yet).

Builds the program in the sandboxed runner, then prints a JSON summary:
  ok / error, the check feedback (the same list Studio sends back to the model: interference, joints, MOTION, screw
  access, floating parts, one solid per part, feature audit, rounding...), per-part form notes (near-flush steps,
  radius families, seam lines), phase timings,
and writes out_dir/render.png (colour render) plus, with --drawings, a dimensioned sheet per unique printed part
and the assembly sheets (out_dir/drawings/, drawings.pdf). --no-render skips the render (checks only: ~10x faster per
round). stdout carries only the JSON (library noise goes to stderr). Exit code 0 only when the build is ok and the
feedback list is empty.

To design a part next to a joint, draw it in 2D first: python -m cad_bench.layout_sheets program.py out_dir
[--joint NAME] [--slab d0,d1] [--outline "u,v u,v ..."] writes a sheet per joint (what it sweeps, what stays) and checks a
proposed outline against it (occ_services/layout2d.py; extrude the outline with pcad.rounded_profile).

EVERY ROUND, LOOK AT EVERY VIEW in "review_views": render.png (colour iso), views_color.png (six angles, every part its
own colour: seams and overlaps stand out), views.png (the same six in grey) and exploded.png. Overlaps, parts stacked a hairline apart, ears poking past an outline, odd
junctions and mismatched styles hide from a single iso render; the owner caught several that way. The harness also
flags flat faces of two designed parts 0.5-3 mm apart ("Form: ... read as one doubled plate").

ZERO FEEDBACK IS NOT DONE. The checks cannot see load paths, retention or intent: before stopping, review render.png
(and the drawings) against the brief as the app's critic does (occ_services/studio.py CRITIC_SYSTEM): what carries
each load and through what section, what holds every part in place (a lock, a latch, a thrust face), can it be
assembled, does every feature have a job. Fix what that finds and build again. In a blind A/B (docs/CAD_RESEARCH.md)
agent designs that stopped at zero feedback lost 3 of 4 briefs to the app loop, whose critic rounds caught exactly
these (a pan turret hanging on the servo spline, a phone stand held by one detent).
"""

from __future__ import annotations

import asyncio
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
try:                                                      # (build123d imports scikit-learn eagerly: ~0.5-1 s)
    from fastimport import lazy_sklearn                   # (not via occ_services: its __init__ prints)
    lazy_sklearn()
except Exception:                                         # noqa: BLE001
    pass

import contextlib  # noqa: E402
import time  # noqa: E402

def _quiet_package() -> None:
    """import the occ_services package with stdout sent to stderr (its import-time prints - an LLM client warning -
    must stay off the JSON on stdout)"""
    if "occ_services" not in sys.modules:
        with contextlib.redirect_stdout(sys.stderr):
            import occ_services  # noqa: F401


class _LazyStudio:
    """occ_services.studio, imported on first use: a command handed to a warm worker (_warm_cli) never pays for it"""
    def __getattr__(self, name):
        global studio
        with contextlib.redirect_stdout(sys.stderr):    # import-time prints (e.g. an LLM client warning) stay off stdout
            from occ_services import studio as _s
        studio = _s
        return getattr(_s, name)


studio = _LazyStudio()


def summarize(res: dict, summary: dict, plan=None, code: str = "") -> dict:
    """The per-round verdict both loops read (this CLI and the app's agent mode): feedback first, then the numbers."""
    _quiet_package()
    from occ_services import check_plan
    plan = plan or check_plan.plan_for("")              # no plan: every check blocks
    sp = check_plan.split(res, plan, studio.check_feedback)
    summary["feedback"] = sp["feedback"]                # what blocks, under the program's INTENT / CHECKS
    if res.get("solidcraft"):                           # the SolidCraft designs the parts came from (copied beside the
        summary["solidcraft"] = res["solidcraft"]       # build: the person opens and edits them in SolidCraft)
    if sp["advisory"]:
        summary["advisory"] = sp["advisory"]            # raised, shown, not blocking for this intent
    summary["by_check"] = sp["by_check"]                # which check raised how many (cad_bench.check_matrix reads it)
    if res.get("placeholders"):                         # stand-ins left: checked, but not the real part yet
        summary["placeholders"] = res["placeholders"]
    if res.get("references"):                           # the real products the choices follow
        summary["references"] = res["references"]
    imp = list(res.get("improve") or [])                # what to improve next: the design's IMPROVE, then stand-ins left
    for n, why in (res.get("placeholders") or {}).items():
        imp.append({"what": f"Replace the stand-in '{n}' with the real part", "why": str(why), "parts": [n]})
    if imp:
        summary["improve"] = imp
    summary["plan"] = plan.describe()
    if code:                                            # checks that did not run: nothing declared for them
        un = plan.unchecked(code)                       # "zero feedback" covers only what was declared
        if un:
            summary["plan"]["unchecked"] = {**un, "_": "not run: nothing declared for them. Declare what the design "
                                                       "has (a motor: ACTUATORS, DRIVE; a load: STRUCTURE; power: ELECTRICAL)."}
    studio.check_feedback(res)                          # (sets res["imported_notes"])
    if res.get("imported_notes"):                       # findings only among the owner's imported parts (IMPORTED)
        summary["imported_notes"] = res["imported_notes"]
    summary["parts"] = [{k: p.get(k) for k in ("name", "bbox", "solids", "seams", "scoops") if k != "scoops" or p.get(k)}
                        for p in res.get("parts") or []]
    summary["purchased"] = res.get("purchased")
    if res.get("mass"):                                  # balance / CG / inertia (MASSES, DENSITY in the program)
        summary["mass"] = {k: v for k, v in res["mass"].items() if k != "parts"}
    if res.get("balance"):                               # BALANCE: per mode the plant, the catch, the margins, the gains
        summary["balance"] = res["balance"]
    if res.get("check_seconds"):                        # seconds per check step (occ_runner._CHECK_STEPS)
        summary["check_seconds"] = {k: v for k, v in sorted(res["check_seconds"].items(), key=lambda kv: -kv[1]) if v >= 0.5}
    if res.get("check_graph"):                          # the check engine: which checks ran, which were replayed
        cg = res["check_graph"]                         # (nothing they read changed), its wall / CPU seconds
        summary["check_graph"] = {"wall_s": cg.get("wall_s"), "cpu_s": cg.get("cpu_s"), "ran": len(cg.get("ran") or []),
                                  "replayed": len(cg.get("cached") or []),
                                  **{k: cg[k] for k in ("not_stored", "stalled", "undeclared") if cg.get(k)}}
    if res.get("mesh_cache"):                           # poses that reused a placed mesh (speed, not a check)
        summary["mesh_cache"] = res["mesh_cache"]
    if res.get("incr_cache"):                           # booleans / meshes reused from earlier builds (speed)
        summary["incr_cache"] = res["incr_cache"]
    if res.get("reactive"):                             # a watch session's program run: statements re-run / reused
        summary["reactive"] = res["reactive"]
    if res.get("warm_fallback"):                        # the warm build crashed; this result is the cold one's
        summary["warm_fallback"] = True
    if res.get("joint_torque"):
        summary["joint_torque"] = res["joint_torque"]
    if res.get("motion"):                               # every MOTION pose checked: value, builds, interference
        summary["motion"] = [{k: m[k] for k in ("param", "value", "ok", "a", "b", "volume", "min_gap", "stop", "outputs",
                                                "gears", "unchecked", "snap", "support", "error") if k in m}
                             for m in res["motion"] if isinstance(m, dict)]
    if res.get("stance"):                               # leg joint torques per stance case (STANCE), worst per joint
        summary["stance"] = {k: v for k, v in res["stance"].items() if k in ("worst", "factor", "limits", "error")}
    if res.get("actuators"):                            # each MOTION parameter's actuator: ratio, need vs stall, speed
        summary["actuators"] = res["actuators"]
    if res.get("require"):                              # functional requirements: values per pose, pass/fail
        summary["require"] = res["require"]
    if res.get("tendons"):                              # tendon drives: loops, sheaths, coupling matrix, tensions
        summary["tendons"] = res["tendons"]
    if res.get("function"):                             # drive paths, wheels, traction
        summary["function"] = res["function"]
    if res.get("boards"):                               # catalogue electronics: ports, views, mounting, removal
        summary["boards"] = [{k: v for k, v in b.items() if k != "ports"} for b in res["boards"]]
    if res.get("thermal"):
        summary["thermal"] = res["thermal"]
    if res.get("play"):                                 # free-play budget per output
        summary["play"] = res["play"]
    if res.get("cnc"):                                  # machined parts: setups, undercuts, sharp inside corners
        summary["cnc"] = {n: ({k: r[k] for k in ("setups", "unreachable", "sharp_corners")} if isinstance(r, dict) and "setups" in r else r)
                          for n, r in res["cnc"].items()}
    if res.get("joint_loads"):
        summary["joint_loads"] = res["joint_loads"]
    if res.get("bolts"):
        summary["bolts"] = res["bolts"]
    if res.get("electrical"):                           # circuit: battery budget, wire currents, route checks
        summary["electrical"] = {k: v for k, v in res["electrical"].items() if k not in ("graph", "loads")}
    if res.get("structure"):                            # FEA per load case: peak stress, margin, deflection
        summary["structure"] = res["structure"]
    if res.get("support"):                              # standing robot: CG margin inside the feet (modelled pose)
        summary["support"] = res["support"]
    if res.get("bed_fit"):                              # printed parts that need the diagonal, or do not fit at all
        summary["bed_fit"] = res["bed_fit"]
    if res.get("motion_load"):
        summary["motion_load"] = [{k: v for k, v in r.items() if k != "loads"} | {"loads": [x["load"] for x in r["loads"]]}
                                  | ({"outputs": [x.get("outputs") for x in r["loads"]]} if any("outputs" in x for x in r["loads"]) else {})
                                  for r in res["motion_load"]]
    if res.get("joints"):                               # each joint: ok, range swept, clear-to on a collision
        summary["joints"] = [{k: j.get(k) for k in ("joint", "range", "ok", "angle", "clear_to", "with", "samples", "min_clearance",
                                                    "fine_partial", "error") if j.get(k) is not None}
                             for j in res["joints"]]
    return summary


def main(prog: str, out: str, drawings: bool = False, render: bool = True, log: str = None, quick: bool = False,
         view: bool = False) -> int:
    if str(prog).endswith(".sc"):                       # a bare SolidCraft design: through its generated program
        from cad_bench.studio_view import _sc_program
        prog = _sc_program(prog)
    if view:                                            # --view: the browser viewer on out/ (one per folder, reused)
        from cad_bench import studio_view
        viewer_url = studio_view.round_started(prog, out, 'quick' if quick else 'full')
        print(f"viewer: {viewer_url}", file=sys.stderr, flush=True)
    t_wall = time.time()
    if view:
        _watch_stop(out, t_wall)
    got = {}
    on_event = None
    if view:                                            # the first look and each check's findings on the page too
        from cad_bench import studio_view
        on_event = lambda kind, **kw: studio_view.round_event(out, prog, kind, **kw)
    summary, rc = run_round(prog, out, drawings, render, quick, stream=render, on_event=on_event, on_built=lambda res, _s: got.update(colors=res.get("colors"), materials=res.get("materials"), process=res.get("process"),
                                                                                     placeholders=res.get("placeholders"), references=res.get("references")))
    if view:                                            # --view: the round as a version in the browser viewer
        from cad_bench import studio_view
        summary["viewer"] = viewer_url                  # (no browser tab opened for an unattended run: give the
        try:                                            #  person this address)
            summary["viewer_version"] = studio_view.publish(out, prog, summary, since=t_wall,
                                                            **({} if rc == 1 else {"colors": got.get("colors"), "materials": got.get("materials"),
                                                                                       "process": got.get("process"),
                                                                                       "placeholders": got.get("placeholders"),
                                                                                       "references": got.get("references")}))
        except Exception as e:
            summary["viewer_error"] = f"{type(e).__name__}: {e}"
    if rc == 1:
        print(json.dumps(summary, indent=1))
        _log(log, summary, t_wall, failed=True)            # a failed round is a round too
        return 1
    if quick and os.environ.get("PROMETHEUS_BACKGROUND_FULL", "1") != "0":
        try:                                            # the full tier queued behind the draft round (its findings
            _background_full(prog, out, summary)        #  come with the next round): no wait for its slow checks
        except Exception as e:
            summary["background_full_error"] = f"{type(e).__name__}: {e}"
    print(json.dumps(summary, indent=1, default=str))
    _log(log, summary, t_wall)
    return rc


def _version(prog: str) -> str:
    """the program and the Python files beside it (its build scripts), as one hash"""
    import hashlib
    h = hashlib.sha1()
    d = Path(prog).resolve().parent
    for f in sorted([Path(prog).resolve()] + [q for q in d.glob("*.py") if q.resolve() != Path(prog).resolve()]):
        try:
            h.update(f.name.encode() + f.read_bytes())
        except OSError:
            pass
    return h.hexdigest()[:16]


def _background_full(prog: str, out: str, summary: dict) -> None:
    """The full tier as a queue behind the draft rounds (Dec 8, the owner: work that is not useful at once waits).
    The last background full round's findings join this round's summary ("full_tier": for this version or an
    earlier one); then a full round of this version starts detached into out/.full (one at a time: a run for an older
    version is stopped). PROMETHEUS_BACKGROUND_FULL=0 turns it off."""
    import signal
    import subprocess
    full = Path(out) / ".full"
    full.mkdir(parents=True, exist_ok=True)
    ver = _version(prog)
    done = full / "summary.json"
    if done.exists():
        try:
            meta = json.loads((full / "version.json").read_text())
            txt = done.read_text()
            res = json.JSONDecoder().raw_decode(txt[txt.index("{"):])[0]
            fb = [str(f) for f in res.get("feedback") or []]
            summary["full_tier"] = {"for": "this version" if meta.get("version") == ver else "an earlier version",
                                    "age_s": round(time.time() - done.stat().st_mtime), "ok": res.get("ok"),
                                    "feedback": fb[:12]}
            if meta.get("version") == ver and fb:
                summary["feedback"] = list(summary.get("feedback") or []) + [f"[full tier] {f}" for f in fb]
        except Exception:
            pass
    if summary.get("full_tier", {}).get("for") == "this version":
        return                                          # (this version's full round is done: nothing to queue)
    pidf = full / "pid.json"
    try:
        run = json.loads(pidf.read_text())
        os.kill(int(run["pid"]), 0)                     # still running
        if run.get("version") == ver:
            summary.setdefault("full_tier", {})["running"] = "this version"
            return
        os.killpg(int(run["pid"]), signal.SIGTERM)      # (an older version's: this one replaces it)
    except Exception:
        pass
    cmd = (f"{sys.executable!r} -m cad_bench.agent_build {str(prog)!r} {str(full / 'out')!r} --full --no-view "
           f"> {str(full / 'summary.part')!r} 2>/dev/null; mv {str(full / 'summary.part')!r} {str(done)!r} && "
           f"echo '{json.dumps({'version': ver})}' > {str(full / 'version.json')!r}")
    env = dict(os.environ, PROMETHEUS_BACKGROUND_FULL="0")
    p = subprocess.Popen(["/bin/sh", "-c", cmd], cwd=str(Path(__file__).resolve().parents[1]), env=env,
                         start_new_session=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL)
    pidf.write_text(json.dumps({"pid": p.pid, "version": ver}))
    summary.setdefault("full_tier", {})["running"] = "this version (started)"


def _watch_stop(out: str, since: float) -> None:
    """the person pressed Stop in the viewer during this round: end it at once (exit 5) so the agent reads their
    feedback instead of finishing a round they no longer want"""
    import threading
    f = Path(out) / "stop.request"
    def poll():
        while True:
            time.sleep(0.5)
            try:
                if float(f.read_text()) >= since:
                    print(json.dumps({"ok": False, "stopped": True, "next": "The person stopped this round in the "
                                      "viewer. Read their feedback: python -m cad_bench.studio_view next " + str(out)}),
                          flush=True)
                    os._exit(5)
            except (OSError, ValueError):
                pass
    threading.Thread(target=poll, daemon=True).start()


def view_default(argv) -> bool:
    """the browser viewer opens on every build unless --no-view, PROMETHEUS_NO_VIEW=1, or a test / CI run: the person
    sees the design without asking for it (--view still forces it on)"""
    if "--view" in argv:
        return True
    return "--no-view" not in argv and not any(os.getenv(k) for k in ("PROMETHEUS_NO_VIEW", "CI", "PYTEST_CURRENT_TEST"))


COPY_SHARE = 0.3                 # a new program sharing this share of its lines with a design was copied from it


def copied_from(prog: str):
    """(design, share) when a NEW program (not a design in cad_bench/projects, nor a gallery copy of one) shares
    COPY_SHARE of its meaningful lines (code over 25 characters, not comments) with an existing design: it was started
    from that design, and carries its numbers, layout and REQUIRE, written for another brief. None otherwise."""
    import subprocess
    projects = Path(__file__).resolve().parent / "projects"
    pp = Path(prog).resolve()
    try:                                                # (a viewer version's program.py: judge the file it came from)
        pp = Path(json.loads((pp.parent / "meta.json").read_text())["program"]).resolve()
    except Exception:
        pass
    try:
        tracked = set(subprocess.run(["git", "ls-files", "--", "."], cwd=projects, capture_output=True, text=True,
                                     timeout=20).stdout.split())
    except Exception:
        return None
    if any(Path(t).name == pp.name for t in tracked):  # (an existing design, or a gallery copy of one)
        return None
    norm = lambda t: {ln.strip() for ln in t.splitlines() if len(ln.strip()) > 25 and not ln.strip().startswith("#")}
    mine = norm(pp.read_text(errors="replace"))
    if len(mine) < 40:
        return None
    best = None
    for t in tracked:
        f = projects / t
        if not t.endswith(".py") or f.resolve() == pp:
            continue
        share = len(mine & norm(f.read_text(errors="replace"))) / len(mine)
        if share >= COPY_SHARE and (best is None or share > best[1]):
            best = (t, round(share, 2))
    return best


def run_round(prog: str, out: str, drawings: bool = False, render: bool = True, quick: bool = False,
              job_extra: dict = None, on_built=None, stream: bool = False, on_event=None):
    """one build round: (summary, exit code) as main prints and returns them. job_extra: more runner job keys
    (the watch mode's events_path); on_built(res, summary): called when the checks are done, before the renders."""
    _quiet_package()
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)
    code = Path(prog).read_text()
    from occ_services import check_plan
    plan = check_plan.plan_for(code)                    # INTENT / CHECKS: which checks block, advise or do not run
    job_extra = dict(job_extra or {})
    look_th, look_stop, look_got = None, None, {}
    if render or on_event is not None:                  # the first look as soon as the geometry exists, then each
        import threading                                # check's verdict as it lands (_round_stream)
        ev_path = Path(job_extra.get("events_path") or out_p / ".runner_events.jsonl")
        if "events_path" not in job_extra:
            job_extra["events_path"] = str(ev_path)
            with contextlib.suppress(OSError):
                ev_path.unlink()
        if render:
            with contextlib.suppress(OSError):
                (out_p / "look.png").unlink()           # (never last round's picture for this round's program)
        look_stop = threading.Event()
        real_out = sys.stdout
        router = sys.stdout = _ThreadStdout(real_out)
        want = stream or on_event is not None
        look_th = threading.Thread(target=_round_stream, args=(out_p, ev_path, look_stop, look_got, time.time()),
                                   kwargs={"plan": plan if want else None, "look": render, "on_event": on_event,
                                           "say": stream, "out": real_out, "router": router,
                                           "fb_fn": studio.check_feedback if want else None},   # (imported here)
                                   daemon=True)
        look_th.start()
    try:
        # the program's own path: its __file__ in the runner (a SolidCraft program finds its .sc beside it; the
        # viewer runs a copy, STUDIO_PROGRAM_FILE is the original)
        prog_file = os.environ.get("STUDIO_PROGRAM_FILE") or str(Path(prog).resolve())
        res = asyncio.run(studio.build(code, out_p, quick=quick, flags={"program_file": prog_file, **plan.job_flags(), **job_extra}))
    finally:
        if look_th is not None:
            look_stop.set()
            look_th.join(60)                            # (a look still shading: its picture is part of the round)
            if sys.stdout is router:
                sys.stdout = real_out
    summary = {"ok": bool(res.get("ok")), "tier": "quick" if quick else "full", "error": res.get("error"),
               "timings": res.get("timings")}
    if summary["timings"] is not None:
        for k in ("look_s", "first_check_s"):
            if look_got.get(k) is not None:
                summary["timings"][k[:-2]] = look_got[k]
    if not res.get("ok"):
        summary["traceback"] = (res.get("traceback") or "")[-2500:]
        return summary, 1
    summarize(res, summary, plan, code)
    if on_built is not None:
        on_built(res, summary)
    t = time.time()
    if render:
        try:
            with contextlib.redirect_stdout(sys.stderr):
                renders = studio.render_outputs(out_p, Path(prog).stem, res.get("parts"), res.get("purchased"), res.get("colors"),
                                               explode=res.get("explode"), drawings=drawings or not quick)
            summary["render"] = str(out_p / "render.png") if (out_p / "render.png").exists() else renders
            # look at EVERY view each round: overlaps, stacked plates, ears and gaps hide from a single iso render
            studio.schematic_png(res, out_p, Path(prog).stem)
            summary["review_views"] = [str(out_p / f) for f in ("look.png", "render.png", "views_color.png", "closeups.png",
                                                                "views.png", "exploded.png", "schematic.png")
                                       if (out_p / f).exists()]
        except Exception as e:
            summary["render_error"] = str(e)
        summary["timings"]["render"] = round(time.time() - t, 1)
    if drawings:
        t = time.time()
        try:
            from cad_bench.drawing_set import build_set
            with contextlib.redirect_stdout(sys.stderr):
                idx = build_set(prog, out_p / "drawings", Path(prog).stem)
            summary["drawings"] = idx.get("pdf")
            summary["form_notes"] = {s["name"]: s["form"] for s in idx["sheets"] if s.get("kind") == "part" and s.get("form")}
        except Exception as e:
            summary["drawings_error"] = str(e)
        summary["timings"]["drawings"] = round(time.time() - t, 1)
    cf = copied_from(prog)
    if cf:                                              # (agent_instructions 00b: every new design starts fresh)
        summary["feedback"] = [f"Copied design: {int(cf[1] * 100)} % of this program's lines are cad_bench/projects/{cf[0]}'s. "
                               f"A new design starts fresh from its own brief: that design's numbers, layout, REQUIRE and spec "
                               f"header were written for another brief and still pass the checks. Rewrite it from a blank "
                               f"file using the library (pcad, boards, occ_services) only."] + list(summary["feedback"])
        summary.setdefault("by_check", {})["copied_design"] = {"level": "block", "n": 1}
    if quick and not summary["feedback"]:
        summary["next"] = ("quick checks clean; the feature audit, screw access, FEA and the full joint sweep did not run: "
                           "build once more with --full before calling it done")
    if not summary["feedback"] and not summary.get("improve"):
        summary["next"] = (summary.get("next", "") + " Before you stop, list the design's weakest points in IMPROVE = "
                           "[{\"what\", \"why\", \"parts\"}] (shown in the viewer as what to do next): what a "
                           "better version of this kind of thing has that this one lacks.").strip()
    if not summary["feedback"] and summary.get("placeholders"):
        ph = summary["placeholders"]
        summary["next"] = (summary.get("next", "") + f" Not finished: {len(ph)} placeholder part(s) still stand in for "
                           f"the real one ({', '.join(list(ph)[:6])}{'...' if len(ph) > 6 else ''}): model each from the "
                           f"maker's drawing or STEP (or measure it), then drop it from PLACEHOLDER.").strip()
    if not summary["feedback"]:
        summary["next_tools"] = plan.next_tools()       # what this intent calls for beyond the checks
    first = ("ok", "tier", "error", "plan", "feedback", "advisory", "by_check", "next", "next_tools", "review_views", "traceback")          # the verdict before the long per-pose data
    summary = {**{k: summary[k] for k in first if k in summary}, **{k: v for k, v in summary.items() if k not in first}}
    return summary, (2 if summary["feedback"] else (3 if quick else 0))


LOOK_DIRS = {"iso": (1.0, -1.0, 0.7), "front": (0.0, -1.0, 0.0), "right": (1.0, 0.0, 0.0), "back": (0.0, 1.0, 0.0),
             "left": (-1.0, 0.0, 0.0), "top": (0.0, -0.05, 1.0)}   # (side views true orthographic, as a drawing's: a
#   0.1 tilt showed every flat top edge-on as a dark strip that read as a ledge on every part - Dec 9, the owner)


def look(prog: str, out: str, ref: str = None, size: int = 420, views=("iso", "front", "right", "back", "left", "top"),
         hide=()) -> int:
    """the --look tier: the program's parts shaded in ``views`` (LOOK_DIRS names or "x,y,z"), no checks"""
    import os
    import numpy as np
    from PIL import Image
    if str(prog).endswith(".sc"):                       # a bare SolidCraft design (as main)
        from cad_bench.studio_view import _sc_program
        prog = _sc_program(prog)
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    os.environ["STUDIO_LOOK"] = "1"
    os.environ.setdefault("PROMETHEUS_DEFER_ROUTES", "1")   # (a look is the shapes: no cable routes - 20 routes were
    #   33 s of a 66 s Microduck look round, Dec 9; the checked tiers route them)
    summary = {"ok": False, "tier": "look", "checked": False}
    try:
        import fastmove                 # (Location * shape without a discarded B-rep copy: same shapes)
        fastmove.install()
        with contextlib.redirect_stdout(sys.stderr):
            g = _run_program_memo(prog)
    except Exception:
        import traceback
        summary["traceback"] = traceback.format_exc()[-2500:]
        print(json.dumps(summary, indent=1))
        return 1
    t_prog = time.time() - t0
    parts = g.get("parts") or {"result": g.get("result")}
    colors = dict(g.get("COLORS") or g.get("colors") or {})
    try:                                                # catalogue parts in their catalogue colour, as the full tier
        import boards                                   # shows them (the program's own COLORS win)
        for n_, s_ in parts.items():
            lab = str(getattr(s_, "label", "") or "")
            if n_ not in colors and lab.startswith("board:"):
                c_ = (boards.CATALOG.get(lab.split(":")[1]) or {}).get("color")
                if c_:
                    colors[n_] = c_
    except Exception:
        pass
    import subd
    t_mesh = time.time()
    shown = [(n, s_) for n, s_ in parts.items() if s_ is not None and n not in hide]   # --hide: a shell, a cover
    groups = {n: _own_colour_groups(s_) if n not in colors else None for n, s_ in shown}
    _look_prefetch([g for n, s_ in shown for g, _ in (groups[n] or [(s_, None)])])
    named = []                                          # (part, [(mesh, rgb), ...]): a bought part drawn in colours
    for n, s_ in shown:                                 # (a QDD actuator's black can, silver flange, yellow XT30)
        segs = groups[n] or [(s_, None)]                # shows each solid in its own colour; COLORS still wins
        named.append((n, [(_look_mesh(g), hexrgb(colors.get(n)) if c is None else c) for g, c in segs]))
    items = [(m, c) for _, segs in named for m, c in segs if m is not None]
    if any(m is None for _, segs in named for m, _ in segs):
        print(f"look: {sum(m is None for _, segs in named for m, _ in segs)} piece(s) could not be meshed, left out",
              file=sys.stderr)
    t_mesh = time.time() - t_mesh
    _look_glb(named, out_p / "look.glb")                # the same meshes for a browser viewer (watch mode)
    if os.environ.get("STUDIO_LOOK_EVENTS"):            # (watch mode: the model can be shown before the shading)
        try:
            with open(os.environ["STUDIO_LOOK_EVENTS"], "a") as f:
                f.write(json.dumps({"event": "geometry", "glb": str(out_p / "look.glb"), "n_parts": len(items),
                                    "parts": [n for n, segs in named if any(m is not None for m, _ in segs)]})
                        + "\n")
        except OSError:
            pass
    sc_design = g.get("SC_DESIGN")                     # a SolidCraft design: the look is SolidCraft's own render
    shot_ok = False                                     #  (cad_bench.sc_shot, ~0.3 s a view: what the app shows -
    if sc_design and os.environ.get("LOOK_SC_SHOT", "1") != "0" and not ref:   # real bought parts, colours, edges;
        try:                                            #  Dec 10, the owner: "use this as the harness default")
            from cad_bench.sc_shot import VIEWS, shot
            from PIL import Image as _Im, ImageDraw as _Dr
            vs = [v for v in views if v in VIEWS]
            sheet = _Im.new("RGB", (size * len(vs), size), "white")
            for i_, v in enumerate(vs):
                f_ = str(out_p / f"_shot_{v}.png")
                shot(str(sc_design), f_, *VIEWS[v], size=size)
                im_ = _Im.open(f_).convert("RGB")
                _Dr.Draw(im_).text((6, 6), v, fill=(40, 40, 40))
                sheet.paste(im_, (i_ * size, 0))
                os.remove(f_)
            sheet.save(out_p / "look.png")
            shot_ok = True
            summary["look_renderer"] = "solidcraft"
        except BaseException as e:                      # noqa: BLE001  (no moving joint, an old SolidCraft: the mesh
            summary["sc_shot_error"] = str(e)[:200]     #  render below)
    if not shot_ok:
        _look_sheet(items, views, size, ref).save(out_p / "look.png")
    not_ready = []                                      # (fasteners first: a design shown to a person without the
    try:                                                #  screws JOINS names is not a design yet - Dec 9, the owner;
        import kinematics                               #  the check is a contact test, ~1 s)
        t_j = time.time()
        jc = kinematics.join_claims([(n, s_) for n, s_ in parts.items() if s_ is not None],
                                    g.get("JOINS") if isinstance(g.get("JOINS"), (list, tuple)) else [])
        not_ready = [f"{c['a']} - {c['b']}: \"{c['how']}\" but no {c['kind']} touches both" for c in jc]
        summary["fasteners_s"] = round(time.time() - t_j, 2)
    except Exception as e:                              # noqa: BLE001
        summary["fasteners_error"] = str(e)[:200]
    if os.environ.get("FORM_PROBES") == "1":            # (narrow form probes - sharp edges, bulk - are tools to call
        pass                                            #  when a view round shows something: cad_bench.form_probe;
    try:                                                #  not gates every round, Dec 10 the owner) RED FLAG: a made
        if os.environ.get("FORM_PROBES") != "1":        #  part that reads unfinished (Dec 9, the
            raise _SkipProbes()
        t_f = time.time()                               #  owner: "if any user sees that they will give up forever"):
        bought = [str(p_) for p_ in (g.get("PURCHASED") or [])]   # sharp edges - blocks unioned, shells creased
        form_ok = g.get("FORM_OK") if isinstance(g.get("FORM_OK"), dict) else {}   # into each other, edges unbroken
        for n, s_ in parts.items():
            if s_ is None or n in form_ok or any(n == b_ or n.startswith(b_) for b_ in bought):
                continue
            sc_, worst = sharp_edges(s_)
            if sc_ > SHARP_RED:
                not_ready.append(f"RED FLAG {n}: sharp-edge score {sc_:.1f} (a finished part ~0-1): it reads as "
                                 f"blocks unioned or unfinished - longest sharp edges (mm, at): {worst}. Draft it in "
                                 f"views (scdesign.view_solid) and edge_break it, or one shell (link_shell); a sharp "
                                 f"edge a job needs: FORM_OK = {{{n!r}: \"why\"}}")
        proc = g.get("PROCESS") if isinstance(g.get("PROCESS"), dict) else {}
        for n, segs in named:                           # BULK: solid thicker than the part's process needs
            if n in form_ok or any(n == b_ or n.startswith(b_) for b_ in bought) or n not in parts:
                continue
            ms = [m for m, _ in segs if m is not None]
            if not ms:
                continue
            import trimesh as _tm
            pr = str(proc.get(n, "fdm"))
            mx = BULK_MAX.get(pr, 12.0)
            sh, tk = bulk(_tm.util.concatenate(ms), mx)
            if sh > 0.25:
                not_ready.append(f"BULK {n}: {sh:.0%} of its surface backs onto solid thicker than {mx:g} mm (its "
                                 f"process {pr!r}; thickest {tk:.0f} mm): hollow it (shell), pocket it, thin it, "
                                 f"or make it from bent sheet - set PROCESS for how it is made; FORM_OK if the mass "
                                 f"is its job")
        summary["form_s"] = round(time.time() - t_f, 2)
    except _SkipProbes:
        pass
    except Exception as e:                              # noqa: BLE001
        import traceback as _tb
        summary["form_error"] = _tb.format_exc()[-600:]
    try:                                                # (joints held from one side: named for the review - a wrist
        import kinematics, trimesh                      #  may be, a shoulder or an elbow carrying the arm should not)
        t_s = time.time()
        mesh_of = {n: trimesh.util.concatenate([m for m, _ in segs if m is not None]) for n, segs in named
                   if any(m is not None for m, _ in segs)}
        js = g.get("JOINTS") if isinstance(g.get("JOINTS"), (list, tuple)) else []
        one = kinematics.one_sided_joints(mesh_of, js)
        if one:
            summary["one_sided_joints"] = [o["joint"] for o in one]
        summary["structure_s"] = round(time.time() - t_s, 2)
    except Exception as e:                              # noqa: BLE001
        summary["structure_error"] = str(e)[:200]
    try:                                                # bolted parts seated: a JOINS entry naming screws whose two
        import numpy as _np                             #  parts stand apart (the YAM wrist 1.0 mm off J4's flange,
        from scipy.spatial import cKDTree as _KD        #  the screws bridging the gap - Dec 9)
        mesh_of2 = {n: [m for m, _ in segs if m is not None] for n, segs in named}
        for j_ in (g.get("JOINS") if isinstance(g.get("JOINS"), (list, tuple)) else []):
            if len(j_) < 3 or "screw" not in str(j_[2]).lower() or j_[0] not in mesh_of2 or j_[1] not in mesh_of2:
                continue
            import trimesh as _tm
            ma, mb = (_tm.util.concatenate(mesh_of2[k]) for k in j_[:2])
            gap_ = float(_KD(ma.sample(15000)).query(mb.sample(15000))[0].min())
            if gap_ > 0.2:
                not_ready.append(f"{j_[0]} - {j_[1]}: \"{j_[2]}\" but they stand {gap_:.2f} mm apart - seat them")
    except Exception as e:                              # noqa: BLE001
        summary["seat_error"] = str(e)[:200]
    try:                                                # (every junction close: look at junctions.png too)
        t_j2 = time.time()
        nj = junction_sheet(named, out_p / "junctions.png")
        summary["junctions"] = {"n": nj, "sheet": str(out_p / "junctions.png") if nj else None,
                                "s": round(time.time() - t_j2, 2)}
    except Exception as e:                              # noqa: BLE001
        summary["junctions_error"] = str(e)[:200]
    summary["review_checklist"] = REVIEW_CHECKLIST     # (the look is judged by eye, as an engineer does: one glance
    #   at look.png against the reference catches what n-squared geometry checks were slow and noisy at; Dec 9)
    if not_ready:
        summary["not_ready"] = not_ready
    if _REACTIVE_LAST:
        summary["reactive"] = dict(_REACTIVE_LAST)
    summary.update({"ok": True, "review_views": [str(out_p / "look.png")], "n_parts": len(items),
                    "glb": str(out_p / "look.glb") if (out_p / "look.glb").exists() else None,
                    "views": list(views), "timings": {"program": round(t_prog, 1), "mesh": round(t_mesh, 1),
                                                      "look": round(time.time() - t0 - t_prog - t_mesh, 1)},
                    "next": (f"NOT READY TO SHOW: {len(not_ready)} item(s) in not_ready (fasteners the joins name, parts "
                             "that read as boxes): fix them before anyone sees it; then go through review_checklist"
                             if not_ready else "go through review_checklist on look.png AND every close-up in junctions.png (a "
                             "glance, as an engineer); when it all holds, run the quick tier")})
    print(json.dumps(summary, indent=1))
    return 4


SHARP_RED = 1.5                                         # (a made part's sharp-edge score above this reads unfinished)


def junction_sheet(named, path, gap: float = 1.5, radius: float = 45.0, most: int = 16) -> int:
    """every place two parts meet (surfaces within ``gap``), each rendered CLOSE (the parts within ``radius`` of it)
    in a sheet: what a whole-model view hides - a lip, a ledge, an offset, a sliver (Dec 9: a yoke's disc rode out
    under it as a lip and an offset base were called fine from a thumbnail, twice). Returns the number shown."""
    import numpy as np
    import trimesh
    from PIL import Image, ImageDraw
    from scipy.spatial import cKDTree
    from occ_services.render_mesh import color_render
    meshes, cols = {}, {}
    for n, segs in named:
        b = str(n).split("#")[0]
        if b.startswith(("screw", "_")) or b.endswith("probe"):
            continue                                   # (screws meet everything: their joins are the fastener gate's)
        ms = [m for m, _ in segs if m is not None and len(m.faces)]
        if not ms:
            continue
        meshes[n] = trimesh.util.concatenate(ms)
        c0 = segs[0][1]
        if c0 is None:
            cols[n] = (200, 200, 200)
        else:                                          # (0..1 floats from a part's own colours, or 0..255)
            c0 = [float(x) for x in list(c0)[:3]]
            cols[n] = tuple(int(round(x * 255)) if max(c0) <= 1.0 else int(x) for x in c0)
    names = list(meshes)
    pts = {n: meshes[n].sample(2500) for n in names}
    trees = {n: cKDTree(pts[n]) for n in names}
    found = []
    bought = ("motor", "flange", "brg", "bearing", "rail", "carriage", "pinion", "rack", "nut", "washer")
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if str(a).split("#")[0].startswith(bought) and str(b).split("#")[0].startswith(bought):
                continue                               # (two bought parts meeting: their maker designed that)
            lo = np.maximum(meshes[a].bounds[0], meshes[b].bounds[0]) - gap
            hi = np.minimum(meshes[a].bounds[1], meshes[b].bounds[1]) + gap
            if (lo > hi).any():
                continue
            d_, _ = trees[a].query(pts[b], distance_upper_bound=gap)
            near = pts[b][np.isfinite(d_)]
            if len(near) < 3:
                continue
            while len(near):                           # (one junction per contact patch 2 x radius across)
                c = near[0]
                take = np.linalg.norm(near - c, axis=1) < 2 * radius
                found.append((len(near[take]), a, b, near[take].mean(axis=0)))
                near = near[~take]
    found.sort(key=lambda r: -r[0])
    found = found[:most]
    if not found:
        return 0
    allc = np.vstack([m.bounds.mean(axis=0) for m in meshes.values()]).mean(axis=0)
    tile, ncol = 320, 4
    sheet = Image.new("RGB", (ncol * tile, ((len(found) + ncol - 1) // ncol) * tile), "white")
    for k, (_, a, b, c) in enumerate(found):
        crop = []
        for n, m in meshes.items():
            keep = (np.linalg.norm(m.triangles - c, axis=2) < radius).all(axis=1)   # (whole triangles only:
            #   a long one with its centre inside streaked across the crop)
            if keep.any():
                sub = m.submesh([np.nonzero(keep)[0]], append=True)
                crop.append((n, sub))
        out = c - allc
        out = out / (np.linalg.norm(out) or 1.0)
        dr = tuple(float(x) for x in (out + np.array([0.3, -0.3, 0.5])))
        im = color_render(crop, size=tile - 4, colors={n: cols[n] for n, _ in crop}, direction=dr)
        ImageDraw.Draw(im).text((6, 6), f"{a} | {b}", fill=(30, 30, 30))
        sheet.paste(im, ((k % ncol) * tile, (k // ncol) * tile))
    sheet.save(path)
    return len(found)


BULK_MAX = {"fdm": 10.0, "sla": 8.0, "sheet": 4.0, "cast": 12.0, "cnc": 15.0, "machined": 15.0, "turned": 40.0,
            "wood": 40.0}                               # (a made part's thickest sensible solid section, mm, by process)


def bulk(mesh, max_t: float, n: int = 1500):
    """(share, thickest): the share of a part's surface (sampled) whose solid behind it, measured by a ray straight
    in, is thicker than ``max_t``, and the thickest such section (mm). A designer hollows, pockets or thins a part
    by its process; solid blocks are a beginner's (Dec 9, the owner: a YAM wrist web 36 thick 'unnecessarily
    thick ... should not have needed me to step in'). ~0.05 s a part."""
    import numpy as np
    pts, fi = mesh.sample(n, return_index=True)
    nr = mesh.face_normals[fi]
    org = pts - nr * 1e-3
    loc, ri, _ = mesh.ray.intersects_location(org, -nr, multiple_hits=False)
    if not len(ri):
        return 0.0, 0.0
    t = np.linalg.norm(loc - org[ri], axis=1)
    thick = t[t > max_t]
    return float(len(thick)) / n, float(t.max())


def sharp_edges(shape, deg: float = 20.0):
    """(score, edges): the length of a part's sharp edges - two faces meeting at over ``deg`` with no round between,
    hole rims left out (circles, cylinders under r 8) - over the square root of its area, and the longest of them
    as (length, mid point). A finished part rounds every edge but its mating faces': 0 for a bracket drawn in views
    and edge-broken, ~1 for a good beam link; blocks unioned, creases where shells meet and unbroken edges 2-5
    (the YAM copy, Dec 9). Flat faces alone are no defect: a bent bracket is 70 % flat."""
    import math
    owners = {}
    for f in shape.faces():
        for e in f.edges():
            owners.setdefault(e, []).append(f)
    area = sum(f.area for f in shape.faces())
    rows = []
    for e, fl in owners.items():
        if len(fl) != 2 or e.geom_type.name == "CIRCLE" or e.length <= 3.0:
            continue
        if any(f.geom_type.name == "CYLINDER" and (f.radius or 1e9) < 8.0 for f in fl):
            continue
        p = e.position_at(0.5)
        try:
            a = fl[0].normal_at(p).get_angle(fl[1].normal_at(p))
        except Exception:                               # noqa: BLE001
            continue
        if deg < a < 180.0 - 1e-3:
            rows.append((round(e.length, 1), tuple(round(c, 1) for c in p)))
    rows.sort(reverse=True)
    return (sum(r[0] for r in rows) / math.sqrt(area) if area else 0.0), rows[:4]


class _SkipProbes(Exception):
    """the look tier's narrow form probes are off by default (FORM_PROBES=1 runs them; cad_bench.form_probe on demand)"""


REVIEW_CHECKLIST = [                                    # the bar: would a designer with 10 years' experience make this
    "0 The question for every part: would an engineer with 10 years' experience ship this? Not 'is anything broken'",
    #   (no reference needed - most designs have none; Dec 9, the owner)
    "1 Structure first: every feature has a job; joints held on both sides; load paths short",
    "2 One form language: the same section family and corner radius family on every part",
    "3 Proportions: beams as wide as the housings they meet; no thin rod into a fat can",
    "4 Outlines: tangent lines and arcs (scdesign.hull_outline), no kinks or boot-shaped bulges",
    "5 Bought parts real (the maker's model) and housed: no bare motor cans, no grey stand-in boxes",
    "6 Fasteners drawn at every join: screws, clearance holes, counterbores where a head would sit proud",
    "7 Edges broken outside, inside corners not knife-sharp where a part is seen",
    "8 Seams and gaps deliberate and even; nothing floating; nothing poking through a skin",
    "9 A product palette: one body colour, one dark, one sparing accent; bought parts in their own colours",
    "10 Part by part (cad_bench.part_round): no lumps of material beyond the job, no parts that read as blocks unioned",
    "12 Members on their load path: a beam between a clevis's tines runs centred between them, a link joins its "
    "joints along the line between them; any offset has a stated reason (Dec 9: a forearm hugging one tine)",
    "11 Every junction looked at CLOSE (a crop where two parts or two features meet): no lip, ledge, sliver or step - "
    "a whole-arm view hides them (Dec 9: a disc wider than the yoke rode out under it as a lip, called fine from afar)",
]
_REACTIVE_LAST: dict = {}
_T_WALL = [0.0]                                         # when this command started (a dead worker's round is logged too)


def hexrgb(h):
    """"#rrggbb" or the short "#rgb" as rgb 0..1; anything else: neutral grey"""
    if isinstance(h, str) and h.startswith("#") and len(h) in (4, 7):
        h = h if len(h) == 7 else "#" + "".join(c * 2 for c in h[1:])
        return tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5))
    return (0.62, 0.64, 0.68)


def _look_sheet(items, views=("iso", "front", "right", "back", "left", "top"), size: int = 420, ref: str = None,
                quiet: bool = True):
    """the look tier's sheet: ``items`` [(mesh or shape, rgb)] shaded by subd.look in each view (LOOK_DIRS names or
    "x,y,z"), one square tile a view, the reference photo (ref) first at the same height"""
    import numpy as np
    from PIL import Image
    import subd
    dirs = [LOOK_DIRS[v] if v in LOOK_DIRS else tuple(float(x) for x in v.split(",")) for v in views]
    with (contextlib.redirect_stdout(sys.stderr) if quiet else contextlib.nullcontext()):   # (quiet=False: a thread,
        ims = [Image.fromarray((np.clip(subd.look(items, direction=d, size=size), 0, 1) * 255).astype(np.uint8))
               for d in dirs]                                                    #  its prints routed: _ThreadStdout)
    if ref:
        r = Image.open(ref).convert("RGB")
        ims.insert(0, r.resize((max(1, int(r.width * size / r.height)), size)))
    sheet = Image.new("RGB", (sum(i.width for i in ims), size), (215, 219, 224))
    x = 0
    for i in ims:
        sheet.paste(i.convert("RGB"), (x, 0))
        x += i.width
    return sheet


def _glb_colour_items(mesh, colour):
    """[(mesh, rgb)] of a part's GLB mesh for the look: in ``colour`` (its COLORS entry), else in the colours its own
    solids carry (a drawn bought part's black can, silver flange, yellow XT30: the GLB keeps them per face), one mesh
    per colour, else the neutral grey"""
    import numpy as np
    fc = getattr(getattr(mesh, "visual", None), "face_colors", None) if colour is None else None
    if fc is None or getattr(mesh.visual, "kind", None) != "face" or len(fc) != len(mesh.faces):
        return [(mesh, hexrgb(colour))]
    cols, inv = np.unique(np.asarray(fc)[:, :3], axis=0, return_inverse=True)
    if len(cols) < 2:
        return [(mesh, hexrgb(colour))]
    return [(mesh.submesh([np.flatnonzero(inv.ravel() == i)], append=True), tuple(c / 255.0 for c in col))
            for i, col in enumerate(cols)]


class _ThreadStdout:
    """sys.stdout while a round's stream thread runs: that thread's stray prints (a formatter's, the look's) go to
    stderr, every other thread's where they went. (contextlib.redirect_stdout swaps the process-wide sys.stdout: two
    threads' redirects that overlap restore it in the wrong order and leave stdout on stderr for good: a round then
    printed its verdict to stderr.)"""

    def __init__(self, base):
        import threading
        self.base, self.quiet, self._ident = base, set(), threading.get_ident

    def write(self, s):
        return (sys.stderr if self._ident() in self.quiet else self.base).write(s)

    def flush(self):
        for f in (self.base, sys.stderr):
            try:
                f.flush()
            except (OSError, ValueError):
                pass

    def __getattr__(self, k):
        return getattr(self.base, k)


STREAM_ITEMS = 12                # a round streams at most this many findings as lines (the verdict lists them all)


def _say(line: str, out=None) -> None:
    """one streamed line of a round: plain text, no brace (the verdict that follows is the first "{" on stdout), and
    a reader that stopped reading (``| head``) never stops the round"""
    try:
        print(line.replace("{", "(").replace("}", ")"), file=out or sys.stdout, flush=True)
    except (BrokenPipeError, ValueError, OSError):
        pass


def _round_stream(out_p: Path, ev_path: Path, stop, got: dict, t0: float, plan=None, look: bool = True,
                  on_event=None, say: bool = True, out=None, fb_fn=None, router=None) -> None:
    """(a thread beside the runner) tail the runner's event file and say what lands as it lands:

    - at its "geometry" event (every part's GLB written, the checks still to run) the parts shaded in the look tier's
      views: out/look.png, the round's first picture, seconds in, its path the round's first line ("look: ...");
    - then each check's verdict as the check graph lands it (the fast checks first: they finish first):
      "check NODE (N s): BLOCK <item>" for each blocking item it raised, "advise" for advisory ones (at most
      STREAM_ITEMS lines in all; the verdict lists every one), and "checks: all N done (N s)" at the end.
    got["look_s"]: seconds from the round's start to look.png on disk; got["first_check_s"]: to the first check.
    ``on_event(kind, **kw)``: the same news for a viewer ("look", "check_step", "check_graph")."""
    import threading
    if router is not None:                               # (this thread's stray prints: stderr, see _ThreadStdout)
        router.quiet.add(threading.get_ident())
    pos, partial, seen, said = 0, {}, set(), [0]
    n_nodes, n_done = [0], [0]
    if plan is None:
        fb_fn = None
    _out = out

    def handle(r) -> None:
        ev = r.get("event")
        if ev == "start" and n_done[0]:                  # the build run again (cold, after a crash): its own count
            partial.clear()                              # (findings already said are not said twice)
            n_done[0] = 0
        if ev == "geometry" and look and "look_s" not in got:
            try:
                from occ_services.printability import load_glb_part
                d = Path(r.get("out_dir") or out_p)
                colors = dict(r.get("colors") or {})
                items = [it for p in r.get("parts") or [] if p.get("glb") and (d / p["glb"]).exists()
                         for it in _glb_colour_items(load_glb_part(str(d / p["glb"])), colors.get(p["name"]))]
                if items:
                    _look_sheet(items, quiet=False).save(out_p / "look.png")
                    got["look_s"] = round(time.time() - t0, 1)
                    _say(f"look: {out_p / 'look.png'}  ({got['look_s']} s: the parts as built, every look-tier view; "
                         f"the checks are still running)", _out)
                    if on_event is not None:
                        on_event("look", path=str(out_p / "look.png"), seconds=got["look_s"])
            except Exception as e:                       # noqa: BLE001 - the review sheets follow after the checks
                got["look_s"] = None
                print(f"[agent_build] first look skipped: {type(e).__name__}: {e}", file=sys.stderr)
        elif ev == "graph":
            n_nodes[0] = len(r.get("nodes") or [])
            if on_event is not None:
                on_event("check_graph", n=n_nodes[0], cached=sum(1 for x in r.get("nodes") or [] if x.get("cached")))
        elif ev == "check" and fb_fn is not None:
            n_done[0] += 1
            got.setdefault("first_check_s", round(time.time() - t0, 1))
            partial.update(r.get("result") or {})
            try:
                from occ_services import check_plan
                sp = check_plan.split(dict(partial), plan, fb_fn)     # (its prints: stderr, by the router)
            except Exception:                                # noqa: BLE001 - a partial result a formatter cannot read
                return
            new = [("BLOCK", x) for x in sp.get("feedback") or [] if ("b", x) not in seen] + \
                  [("advise", x) for x in sp.get("advisory") or [] if ("a", x) not in seen]
            seen.update(("b" if k == "BLOCK" else "a", x) for k, x in new)
            ts = round(time.time() - t0, 1)
            for k, x in new if say else ():
                if said[0] < STREAM_ITEMS:
                    _say(f"check {r.get('step')} ({ts} s): {k} {' '.join(str(x).split())[:300]}", _out)
                elif said[0] == STREAM_ITEMS:
                    _say(f"check ... ({ts} s): more findings: the verdict below lists them all", _out)
                said[0] += 1
            if on_event is not None:
                on_event("check_step", step=r.get("step"), seconds=r.get("seconds"), status=r.get("status"),
                         feedback=sp.get("feedback") or [], advisory=sp.get("advisory") or [])
        elif ev == "graph_done" and fb_fn is not None and say:
            n_blk = sum(1 for k, _ in seen if k == "b")
            _say(f"checks: all {n_done[0]} done ({round(time.time() - t0, 1)} s): {n_blk} blocking, "
                 f"{len(seen) - n_blk} advisory; the review sheets and the verdict follow", _out)

    while True:
        last = stop.is_set()                             # (once stopped: one more pass reads what is left)
        try:
            with open(ev_path) as f:
                f.seek(pos)
                data = f.read()
        except OSError:
            data = ""
        data = data[:data.rfind("\n") + 1]                 # (a line still being written waits for the next pass)
        pos += len(data)
        for ln in data.splitlines():
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            try:
                handle(r)
            except Exception as e:                       # noqa: BLE001 - news only: the verdict is the record
                print(f"[agent_build] stream: {type(e).__name__}: {e}", file=sys.stderr)
        if last:
            return
        stop.wait(0.05)


def _run_program_memo(prog: str) -> dict:
    """runpy.run_path(prog) with the runner's boolean memo and the incremental cache (an edit re-computes only the
    booleans whose operands changed); a program that reads a cached shape's history (Select.LAST / NEW) is run again
    without them, as occ_runner.run_job does. PROMETHEUS_INCR=0: a plain run."""
    import os
    import runpy
    import occ_runner as orn
    try:                                                 # (loops of booleans batched: geometry the same, faster; a
        import batchops                                  #  look only: the checks' runner does not batch)
        run_path = batchops.run_path
    except ImportError:
        run_path = runpy.run_path
    if not orn._incr_on():
        return run_path(prog, run_name="__main__")
    orn._memo_booleans()
    try:
        import incr_cache
        incr_cache.keep_compounds_whole()
        incr_cache.keep_keys_on_copy()
    except Exception:                                    # noqa: BLE001
        pass
    R = None                                             # a warm session (watch mode): only what an edit touched
    try:
        import reactive
        R = reactive.session()
        if R is not None:
            from kinematics import make_fork_safe
            R = R if make_fork_safe() else None
    except Exception:                                    # noqa: BLE001
        R = None
    orn._MEMO["strong"] = True
    orn._SELECT_GUARD.update(armed=True, tripped=False)
    try:
        with orn._memo_active():
            if R is not None:
                g = R.namespace({"__name__": "__main__", "__file__": os.environ.get("STUDIO_PROGRAM_FILE") or str(Path(prog).resolve())})
                R.on_hit = lambda: orn._MEMO.__setitem__("hits", orn._MEMO["hits"] + 1)
                _REACTIVE_LAST.clear()
                _REACTIVE_LAST.update(R.run(Path(prog).read_text(), g, filename=str(Path(prog).resolve())))
            else:
                g = run_path(prog, run_name="__main__")
        if orn._SELECT_GUARD["tripped"]:
            raise orn._MemoUnsafe()
        if R is not None:
            try:
                import warm_runner
                warm_runner.handoff()
            except Exception:                            # noqa: BLE001
                pass
        return g
    except orn._MemoUnsafe:
        orn._SELECT_GUARD.update(armed=False)
        if R is not None:
            R.reset()
        return run_path(prog, run_name="__main__")
    finally:
        orn._SELECT_GUARD.update(armed=False)
        orn._MEMO["strong"] = False


def _look_prefetch(shapes) -> None:
    """the parts the incremental cache does not have yet, meshed together in forked workers (subd.mesh_many: the
    OCCT mesher holds Python's lock), so _look_mesh then finds them in subd's per-shape cache and stores them"""
    import subd
    miss = []
    try:
        import incr_cache as ic
        on = ic.enabled()
    except Exception:                                    # noqa: BLE001
        ic, on = None, False
    for s_ in shapes:
        if not hasattr(s_, "wrapped"):
            continue
        if on:
            try:
                if ic._path("look", ic.digest("look_mesh", ic.strong_key(s_), 0.3), ".npz").exists():
                    continue
            except Exception:                            # noqa: BLE001
                pass
        miss.append(s_)
    if len(miss) >= 8:
        try:
            subd.mesh_many(miss)
        except Exception:                                # noqa: BLE001  (meshed one by one by _look_mesh)
            pass


def _look_mesh(shape):
    """subd's preview mesh of a part (the look tier's), through the incremental disk cache: a part the last round
    already meshed (same geometry) is read back, the same vertices, faces and normals"""
    import subd
    k = None
    try:
        import incr_cache as ic
        if ic.enabled() and hasattr(shape, "wrapped"):
            k = ic.digest("look_mesh", ic.strong_key(shape), 0.3)
            z = ic.get_arrays("look", k)
            if z is not None:
                import trimesh
                if "none" in z:
                    return None
                m = trimesh.Trimesh(z["v"], z["f"], vertex_normals=z["n"], process=False)
                subd._MESHES[(id(shape), 0.3)] = (shape, m)
                return m
    except Exception:                                    # noqa: BLE001 - no cache: mesh it
        k = None
    m = subd._trimesh(shape)
    if k is not None:              # (every mesh, however quick: one meshed fast off a shared shape's triangulation
        #                               must not be meshed afresh, a hair differently, next round)
        import numpy as np
        if m is None:
            ic.put_arrays("look", k, none=np.zeros(1))
        else:
            ic.put_arrays("look", k, v=np.asarray(m.vertices), f=np.asarray(m.faces), n=np.asarray(m.vertex_normals))
    return m


def _own_colour_groups(shape):
    """[(shape, rgb 0..1), ...] of a part whose solids carry their own colours (pcad's drawn bought parts, a coloured
    board model), one Compound per colour, solids with no colour of their own as None (the part's look colour); None
    when the part has no colours of its own"""
    try:
        import pcad
        sc = pcad.solid_colors(shape)
    except Exception:                                    # noqa: BLE001
        return None
    if not sc:
        return None
    from build123d import Compound
    by = {}
    for s_, c in sc:
        by.setdefault(c, []).append(s_)
    return [(ss[0] if len(ss) == 1 else Compound(children=list(ss)), c) for c, ss in by.items()]


def _look_glb(named, path) -> None:
    """one GLB of the look's meshes, a node per part (its name), coloured as the look (a part in several colours: its
    pieces in one mesh, each face in its piece's colour)"""
    try:
        import numpy as np
        import trimesh
        sc = trimesh.Scene()
        for n, segs in named:
            ms = []
            for m, c in segs:
                if m is None:
                    continue
                mm = trimesh.Trimesh(m.vertices, m.faces, vertex_normals=m.vertex_normals, process=False)
                mm.visual = trimesh.visual.ColorVisuals(mm, face_colors=np.tile(
                    np.round(np.array(c) * 255).astype(np.uint8).tolist() + [255], (len(mm.faces), 1)))
                ms.append(mm)
            if ms:
                mm = ms[0] if len(ms) == 1 else trimesh.util.concatenate(ms)
                sc.add_geometry(mm, node_name=str(n), geom_name=str(n))
        tmp = Path(str(path) + ".tmp")
        tmp.write_bytes(sc.export(file_type="glb"))
        tmp.replace(path)
    except Exception as e:                               # noqa: BLE001
        print(f"look.glb skipped: {e}", file=sys.stderr)


def _log(log, summary, t_wall, failed: bool = False) -> None:
    """--log=file.json: one entry per build round, failed builds included; seconds = wall time of the round."""
    if not log:
        return
    lp = Path(log)
    rounds = json.loads(lp.read_text()) if lp.exists() else []
    fb = summary.get("feedback") or []
    first = (summary.get("error") or "")[:200] if failed else (fb[0][:200] if fb else "")
    rounds.append({"round": len(rounds) + 1, "seconds": round(time.time() - t_wall, 1), "ok": summary["ok"],
                   "n_feedback": None if failed else len(fb), "first_feedback_line": first,
                   "time": time.strftime("%H:%M:%S")})
    lp.write_text(json.dumps(rounds, indent=1))


def _warm_cli() -> int:
    """run this command in a warm worker (occ_services/warm_runner.py: libraries and harness already imported), its
    stdout / stderr this process's own; None when there is no warm server (then it runs here, as before)"""
    import os
    if os.environ.get("STUDIO_WARM_INNER"):            # (always warm: no switch back to the cold path - Dec 10)
        return None
    try:
        import warm_runner
        p = warm_runner.WarmProcess([sys.executable, "-m", "cad_bench.agent_build", *sys.argv[1:]],
                                    cwd=os.getcwd(), env={**os.environ, "STUDIO_WARM_INNER": "1"},
                                    stdout_fd=sys.stdout.fileno(), stderr_fd=sys.stderr.fileno(),
                                    use_session="--look" in sys.argv)    # (quick / full: the runner job runs it)
    except Exception as e:                               # noqa: BLE001
        print(f"[agent_build] warm runner unavailable ({e}); running here", file=sys.stderr)
        return None
    try:
        p.communicate(b"")
    except KeyboardInterrupt:
        p.kill()
        return 130
    if p.returncode is not None and p.returncode < 0:    # the worker died (a kernel segfault, the memory guard): say
        import signal as _signal                          # so as a verdict, and log the round, instead of silence
        try:
            name = _signal.Signals(-p.returncode).name
        except ValueError:
            name = str(-p.returncode)
        summary = {"ok": False, "tier": "look" if "--look" in sys.argv else ("full" if "--full" in sys.argv else "quick"),
                   "error": f"the build worker died ({name}) before it could report: a crash in the CAD kernel on one of "
                            f"the parts (a sweep or blend it cannot mesh or cut), or the memory guard. Run the round with "
                            f"STUDIO_WARM=0 to see which step, and simplify that part's geometry.",
                   "feedback": [f"NOT CHECKED: the build worker died ({name}); no check ran to the end."]}
        print(json.dumps(summary, indent=1))
        logs = [a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--log=")]
        if logs:
            _log(logs[0], summary, _T_WALL[0], failed=True)
    return p.returncode


def _design_files(prog: str) -> list:
    """the files a design is: the program and the build scripts beside it (a SolidCraft design's *_build.py)"""
    d = Path(prog).resolve().parent
    return sorted({Path(prog).resolve(), *d.glob("*_build.py")})


def _design_hash(prog: str) -> str:
    import hashlib
    h = hashlib.sha256()
    for f in _design_files(prog):
        try:
            h.update(f.read_bytes())
        except OSError:
            pass
    return h.hexdigest()[:16]


def sign_off(prog: str, out: str, notes: str) -> int:
    """the look approved, by checklist (REVIEW_CHECKLIST), for the design as it is now: the quick and full tiers
    run only after it (Dec 9, the owner: agents jump ahead to checks and waste time before the look is professional)"""
    look_png = Path(out) / "look.png"
    newest = max((f.stat().st_mtime for f in _design_files(prog) if f.exists()), default=0.0)
    if not look_png.exists() or look_png.stat().st_mtime < newest:
        print("sign-off refused: no look of the design as it is now - run the look tier (--look) after the last edit, "
              "go through review_checklist on look.png, then sign off", file=sys.stderr)
        return 5
    jx = Path(out) / "junctions.png"
    if jx.exists() and jx.stat().st_mtime < newest:
        print("sign-off refused: junctions.png is older than the last edit - run --look again and look at every "
              "junction close (lips, ledges, offsets, slivers) before signing off", file=sys.stderr)
        return 5
    if len(notes.strip()) < 40:
        print("sign-off refused: say how the look meets the checklist (form language, proportions, outlines, housed "
              "parts, fasteners, edges, palette), point by point", file=sys.stderr)
        return 5
    (Path(out) / "look_signoff.json").write_text(json.dumps(
        {"hash": _design_hash(prog), "notes": notes, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
         "checklist": REVIEW_CHECKLIST}, indent=1))
    print(f"look signed off for {Path(prog).name} ({_design_hash(prog)}): the quick tier may run")
    return 0


def _look_gate(prog: str, out: str) -> Optional[str]:
    """why a checked round must wait (no sign-off of the look, or one older than the design's last edit), or None"""
    if os.environ.get("PROMETHEUS_LOOK_GATE", "1") == "0":
        return None
    f = Path(out) / "look_signoff.json"
    if not f.exists():
        return ("the look is not signed off: checks come after the design looks professional. Run --look, go through "
                "review_checklist on look.png, then `agent_build --sign-off PROG OUT \"notes per checklist point\"`")
    try:
        if json.loads(f.read_text()).get("hash") != _design_hash(prog):
            return ("the design changed since its look was signed off: run --look again, check the change against "
                    "review_checklist, and sign off again before checking")
    except (OSError, ValueError):
        return "look_signoff.json is unreadable: sign off again"
    return None


if __name__ == "__main__":
    if "--watch" in sys.argv:
        from cad_bench import watch
        sys.exit(watch.cli(sys.argv[1:]))
    if "--sign-off" in sys.argv:
        _s = [a for a in sys.argv[1:] if not a.startswith("--")]
        sys.exit(sign_off(_s[0], _s[1], " ".join(_s[2:])))
    if "--look" not in sys.argv:
        _s = [a for a in sys.argv[1:] if not a.startswith("--")]
        _why = _look_gate(_s[0], _s[1]) if len(_s) >= 2 else None
        if _why:
            print(json.dumps({"ok": False, "tier": "full" if "--full" in sys.argv else "quick", "gated": True,
                              "error": f"NOT CHECKED: {_why}"}, indent=1))
            sys.exit(5)
    import os as _os
    _a = [a for a in sys.argv[1:] if not a.startswith("--")]
    if _a and _os.environ.get("PROMETHEUS_REACTIVE", "1") != "0" and not _os.environ.get("STUDIO_WARM_INNER"):
        _tier = "look" if "--look" in sys.argv else ("full" if "--full" in sys.argv else "quick")
        _os.environ.setdefault("STUDIO_WARM_SESSION", f"{_tier}:{Path(_a[0]).resolve()}")   # the next round of
        # this program (an agent's design loop) re-runs only the statements its edit touched (warm_runner sessions)
    _T_WALL[0] = time.time()
    _rc = _warm_cli()                                   # the whole command in a warm worker (STUDIO_WARM=0: here)
    if _rc is not None:
        sys.exit(_rc)
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opt = lambda k, d=None: next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith(f"--{k}=")), d)
    if "--look" in sys.argv:
        v = opt("views", "iso,front,right,back,left")           # names: "iso,front"; directions: "1,-0.3,0.2;0,-1,0"
        sys.exit(look(args[0], args[1], opt("ref"), int(opt("size", 420)), tuple(v.split(";" if ";" in v else ",")),
                      hide=tuple(h for h in (opt("hide") or "").split(",") if h)))
    logs = [a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--log=")]
    sys.exit(main(args[0], args[1], "--drawings" in sys.argv, "--no-render" not in sys.argv, logs[0] if logs else None,
                  quick="--full" not in sys.argv, view=view_default(sys.argv)))
