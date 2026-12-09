"""
Prometheus Studio: the v2 build123d generation pipeline, independent of
projects/Supabase so it can back a login-free prototyping page.

    request (text and/or sketch/drawing images)
      -> LLM: DESIGN SPEC + parametric build123d code  (ai_prompts_v2)
      -> sandboxed build (occ_runner subprocess): STEP / STL / GLB + measurements
      -> deterministic checks: build errors, SPEC mismatches, disconnected
         bodies, invalid B-Rep  -> repair loop with the measured facts
      -> optional vision critique on numpy renders (no GL needed) -> repair
      -> engineering drawing (third-angle, dimensioned) for the user to confirm

Benchmarks behind the design (cad_bench/, see its README): compile rate is a
solved problem with this setup; the remaining error is interpretation. That is
why the pipeline surfaces its ASSUMPTIONS and a dimensioned drawing, and why
the UI exposes the parameters for direct editing instead of re-prompting.
"""

from __future__ import annotations

import asyncio
import base64
import json
import os
import re
import sys
import time
import uuid
from pathlib import Path
from typing import Any, AsyncGenerator, Dict, List, Optional, Tuple

from .ai_prompts_v2 import BUILD123D_SYSTEM_PROMPT_V2, EDIT_PROMPT_V2, REPAIR_PROMPT_V2, VARIANTS_INSTRUCTION, user_message_v2
from .occ_runner import RUNNER_RESULT_MARKER
from . import genloop
from .genloop import llm_call, record, span

BACKEND_DIR = Path(__file__).resolve().parent.parent
RUNNER = Path(__file__).resolve().parent / "occ_runner.py"
STUDIO_ROOT = BACKEND_DIR / "occ_artifacts" / "studio"

MAX_BUILD_REPAIRS = int(os.getenv("STUDIO_MAX_BUILD_REPAIRS", "3"))
MAX_CHECK_REPAIRS = int(os.getenv("STUDIO_MAX_CHECK_REPAIRS", "2"))
VISION_CRITIQUE = os.getenv("STUDIO_VISION_CRITIQUE", "1") != "0"
MAX_CRITIQUE_ROUNDS = int(os.getenv("STUDIO_CRITIQUE_ROUNDS", "2"))   # critique -> fix -> critique again
# edits reply with SEARCH/REPLACE blocks instead of the whole program (genloop.EDIT_BLOCKS_FORMAT): a few hundred output
# tokens instead of thousands; a block that does not apply falls back to one full-program turn
EDIT_BLOCKS = os.getenv("STUDIO_EDIT_BLOCKS", "1") != "0"
# the same for the generation loop's repair turns (off until A/B'd on the benchmark with real calls)
REPAIR_BLOCKS = os.getenv("STUDIO_REPAIR_BLOCKS", "0") == "1"
# a build with check findings is also reviewed (when the review is on and has rounds left), and the repair gets both
# lists in one turn instead of fixing the findings first and the review's issues in a later round (off until A/B'd)
GROUPED_REVIEW = os.getenv("STUDIO_GROUPED_REVIEW", "0") == "1"
# interpretations mode: a short planning turn, then one generation turn per reading in parallel (the wait is the
# longest single design instead of all of them written one after another); off until A/B'd
PARALLEL_VARIANTS = os.getenv("STUDIO_PARALLEL_VARIANTS", "0") == "1"
# /studio/edit repairs every check finding after an edit ("all", the default: an edit may also fix what was already
# wrong), or only the ones the edit introduced ("introduced": what annotate_stream does; a design that already had
# findings no longer costs up to MAX_BUILD_REPAIRS extra rounds per edit)
EDIT_REPAIR = os.getenv("STUDIO_EDIT_REPAIR", "all")
BUILD_TIMEOUT_S = int(os.getenv("STUDIO_BUILD_TIMEOUT", "900"))   # CPU seconds per core: an endless-loop guard (240
#                                                                    timed out a 160-part car's first cold round, Nov 20)
# the guard the worker gets (RLIMIT_CPU counts every thread: the numba render kernels and the meshers run on every
# core, so an honest round burns CPU seconds about cores times faster than the wall clock; a 4-core box killed the
# QDD quadruped's first full round at 528 s of wall time)
CPU_BUDGET_S = BUILD_TIMEOUT_S * max(1, os.cpu_count() or 1)   # (every core a build can use: was at most 8)

ARTIFACT_TYPES = {
    ".glb": "model/gltf-binary",
    ".step": "application/step",
    ".stl": "model/stl",
    ".png": "image/png",
    ".py": "text/x-python",
    ".json": "application/json",
    ".pdf": "application/pdf",
    ".gif": "image/gif",
}


# ---------------------------------------------------------------------------
# Jobs & artifacts
# ---------------------------------------------------------------------------


def mem_cap_gb(full: bool) -> float:
    """one build process's memory cap: STUDIO_FULL_MEM_GB / STUDIO_QUICK_MEM_GB, else 4 / 8 GB (sized for the
    16 GB cloud containers that run several jobs) or 40 / 60 % of this machine's memory where that is more (Dec 8: a
    person's own 32-64 GB machine took the cloud's caps)"""
    v = os.getenv("STUDIO_FULL_MEM_GB" if full else "STUDIO_QUICK_MEM_GB")
    if v:
        return float(v)
    from machine import ram_gb
    return max(8.0 if full else 4.0, round(ram_gb() * (0.6 if full else 0.4), 1))

def new_job_id() -> str:
    return time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]


def job_dir(job_id: str) -> Path:
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,64}", job_id or ""):
        raise ValueError("invalid job id")
    d = STUDIO_ROOT / job_id
    d.mkdir(parents=True, exist_ok=True)
    return d


def artifact_path(job_id: str, filename: str) -> Path:
    base = job_dir(job_id).resolve()
    p = (base / filename).resolve()
    if p.parent != base or p.suffix not in ARTIFACT_TYPES:
        raise ValueError("invalid artifact path")
    return p


def artifact_url(job_id: str, filename: str) -> str:
    return f"/studio/artifact/{job_id}/{filename}"


# ---------------------------------------------------------------------------
# Code helpers
# ---------------------------------------------------------------------------

_FENCE = re.compile(r"```(?:python|py)?\s*\n(.*?)```", re.S | re.I)


def extract_code(text: str) -> str:
    blocks = _FENCE.findall(text or "")
    if blocks:
        return max(blocks, key=len).strip()
    m = re.search(r"```(?:python|py)?\s*\n(.*)", text or "", re.S | re.I)
    return m.group(1).strip().rstrip("`") if m else ""


def extract_spec_text(text: str) -> str:
    """Everything the model wrote before its code block (the DESIGN SPEC)."""
    i = (text or "").find("```")
    return (text[:i] if i >= 0 else text or "").strip()


def extract_assumptions(spec_text: str) -> List[str]:
    out, on = [], False
    for line in spec_text.splitlines():
        s = line.strip()
        if re.match(r"^[#*\-\s]*assumptions?\b", s, re.I):
            on = True
            rest = re.sub(r"^[#*\-\s]*assumptions?\s*[:\-]*\s*", "", s, flags=re.I).strip("* ")
            if rest:
                out.append(rest)
            continue
        if on:
            if not s:
                if out:
                    break
                continue
            if re.match(r"^[#*]*\s*[A-Z][A-Za-z ]{2,30}:\s*$", s):
                break
            out.append(re.sub(r"^[-*•\d.)\s]+", "", s))
    return [a for a in out if a][:8]


_NUM = r"-?\d+(?:\.\d*)?(?:[eE]-?\d+)?"
_PARAM_LINE = re.compile(rf"^([A-Z][A-Z0-9_]*(?:\s*,\s*[A-Z][A-Z0-9_]*)*)\s*=\s*({_NUM}(?:\s*,\s*{_NUM})*)\s*(#.*)?$")


def extract_params(code: str) -> List[Dict[str, Any]]:
    """Top-level numeric UPPER_CASE assignments -> editable parameters."""
    params = []
    for ln, line in enumerate(code.splitlines()):
        m = _PARAM_LINE.match(line.strip()) if not line.startswith((" ", "\t")) else None
        if not m:
            continue
        names = [n.strip() for n in m.group(1).split(",")]
        vals = [float(v) for v in re.findall(_NUM, m.group(2))]
        if len(names) != len(vals):
            continue
        comment = (m.group(3) or "").lstrip("# ").strip()
        for n, v in zip(names, vals):
            params.append({"name": n, "value": v, "line": ln, "comment": comment})
    return params


def apply_params(code: str, values: Dict[str, float]) -> str:
    """Rewrite parameter lines with new numeric values (numbers only — safe to expose)."""
    lines = code.splitlines()
    for ln, line in enumerate(lines):
        if line.startswith((" ", "\t")):
            continue
        m = _PARAM_LINE.match(line.strip())
        if not m:
            continue
        names = [n.strip() for n in m.group(1).split(",")]
        vals = re.findall(_NUM, m.group(2))
        if len(names) != len(vals) or not any(n in values for n in names):
            continue
        new_vals = []
        for n, old in zip(names, vals):
            v = values.get(n)
            if v is None:
                new_vals.append(old)
            else:
                fv = float(v)
                if fv != fv or abs(fv) > 1e7:
                    raise ValueError(f"bad value for {n}")
                new_vals.append(repr(int(fv)) if fv.is_integer() and "." not in old and "e" not in old.lower() else repr(fv))
        comment = f"  {m.group(3)}" if m.group(3) else ""
        lines[ln] = f"{', '.join(names)} = {', '.join(new_vals)}{comment}"
    return "\n".join(lines) + ("\n" if code.endswith("\n") else "")


# ---------------------------------------------------------------------------
# Build + render
# ---------------------------------------------------------------------------

QUICK_JOB = {"feature_audit": False, "screw_access": False, "assembly_seq": False, "structure": False, "looks": False, "joint_budget_s": 15,
             "balance_full": False, "defer_routes": True, "form": False, "model_files": False}   # (cable routes, stacked faces and
#   pass-throughs: on the full round, once the parts settle - a draft round stays under ~20 s)


def _timed_out(budget, t0: float) -> str:
    return (f"Build stopped after {time.time() - t0:.0f} s: {budget.tripped}. The limit is STUDIO_BUILD_TIMEOUT "
            f"({BUILD_TIMEOUT_S} s) x cores x the design's size (x{budget.scale:g}: its parts and poses). Raise "
            f"STUDIO_BUILD_TIMEOUT for a larger assembly, or cut the work: fewer MOTION steps, cache pose-independent "
            f"geometry, simpler fillets (or an endless loop).")


async def build(code: str, out: Path, quick: bool = False, flags: Optional[Dict[str, Any]] = None,
                _cold: bool = False) -> Dict[str, Any]:
    """quick=True: the fast tier for iteration rounds; skips the slow whole-model audits (feature audit, screw access,
    FEA) and caps the joint sweep. Run the full tier before calling a design done."""
    job = {"code": code, "out_dir": str(out), "deflection": 0.05,
           "cpu_seconds": CPU_BUDGET_S, **(QUICK_JOB if quick else {}),
           **(flags or {}),                                      # checks the program's plan turns off (check_plan)
           "motion_budget_s": float(os.getenv("STUDIO_MOTION_BUDGET_S", "300")),   # all MOTION poses' re-runs + checks
           # the full tier's FEA meshes a bolted frame while the whole assembly is in memory: 4 GB ran out on a big arm
           "mem_bytes": int(mem_cap_gb(not quick) * 1024 ** 3)}
    t0 = time.time()
    own_events = None
    if not job.get("events_path"):                               # (the runner's events: the budget reads the design's
        import tempfile                                          #  size from them; a file of our own, not in out/)
        fd, own_events = tempfile.mkstemp(prefix="runner_events_", suffix=".jsonl")
        os.close(fd)
        job["events_path"] = own_events
    try:
        return await _build(job, code, out, quick, flags, _cold, t0)
    finally:
        if own_events:
            try:
                os.unlink(own_events)
            except OSError:
                pass


async def _build(job, code, out, quick, flags, _cold, t0) -> Dict[str, Any]:
    rc = so = se = None
    from . import memguard as _mg
    from . import warm_runner                                    # a forked worker of a warm server (same sandbox,
    if warm_runner.enabled() and not _cold:                      # no imports to pay); STUDIO_WARM=0: the cold path
        started: Dict[str, Any] = {}
        budget = _mg.Budget(lambda: getattr(started.get("p"), "pid", None),
                            lambda: started["p"].kill(), CPU_BUDGET_S, job["events_path"])
        try:
            rc, so, se = await warm_runner.run_async([sys.executable, str(RUNNER)], json.dumps(job).encode(),
                                                     cwd=str(BACKEND_DIR), timeout=None,
                                                     env={**os.environ, "PROMETHEUS_OCC_SANDBOX": "1"},
                                                     rss_cap=job["mem_bytes"], started=started)
        except TimeoutError:
            return {"ok": False, "error": _timed_out(budget, t0)}
        except warm_runner.Stalled as e:                         # stuck (no CPU used for minutes): as it always ran
            print(f"[studio] {e}; once more cold", file=sys.stderr)
            rc = so = se = None
        except Exception as e:                                   # no server: the cold subprocess below
            print(f"[studio] warm runner unavailable ({type(e).__name__}: {e}); cold start", file=sys.stderr)
        finally:
            budget.stop()
        if budget.tripped:
            return {"ok": False, "error": _timed_out(budget, t0)}
    ran_warm = so is not None                                    # (the warm worker gave an answer)
    cold_env = {"PROMETHEUS_INCR": "0"} if _cold else {}
    if so is not None and RUNNER_RESULT_MARKER.encode() not in so and (
            rc in (-11, -6) or b"MemoryError" in se or b"bad_alloc" in se) and b"RSS guard" not in se:
        # it crashed (out of memory, a kernel fault): never worse than before - once more as it always ran, a fresh
        # process without the incremental cache
        print(f"[studio] warm build crashed (exit {rc}): once more cold, without the cache", file=sys.stderr)
        so, cold_env = None, {"PROMETHEUS_INCR": "0"}
    if so is None:
        from . import memguard
        proc = await asyncio.create_subprocess_exec(
            sys.executable, str(RUNNER), cwd=str(BACKEND_DIR),
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
            env=memguard.fork_env({**os.environ, "PROMETHEUS_OCC_SANDBOX": "1", **cold_env}))
        guard = memguard.start(proc.pid, job["mem_bytes"], proc.kill)     # (macOS: no address-space cap)
        budget = _mg.Budget(lambda: proc.pid, proc.kill, CPU_BUDGET_S, job["events_path"])
        try:
            so, se = await proc.communicate(json.dumps(job).encode())
        except asyncio.CancelledError:                           # the caller gave up: the runner stops now
            try:
                proc.kill()
            except ProcessLookupError:
                pass
            raise
        finally:
            budget.stop()
            if guard is not None:
                guard.stop()
        if budget.tripped:
            return {"ok": False, "error": _timed_out(budget, t0)}
        if guard is not None:
            se += guard.message()
        rc = proc.returncode
    text = so.decode(errors="replace")
    i = text.rfind(RUNNER_RESULT_MARKER)
    if i < 0:
        import signal as _sig
        err_txt = se.decode(errors="replace")
        el = round(time.time() - t0, 1)
        if rc in (-_sig.SIGXCPU, -_sig.SIGKILL) or "MemoryError" in err_txt or "std::bad_alloc" in err_txt:
            gb = round(job["mem_bytes"] / 1024 ** 3, 1)
            # the advice follows the cause (a memory kill used to tell people to raise the time limit)
            if "MemoryError" in err_txt or "bad_alloc" in err_txt:
                msg = (f"The build was killed after {el} s: it ran out of memory ({gb} GB limit). Raise it with "
                       f"STUDIO_QUICK_MEM_GB / STUDIO_FULL_MEM_GB if the machine has the room, or cut the peak: "
                       f"route a PCB once and cache it (cached_route), fewer parts meshed at once, simpler vendor "
                       f"models.")
            else:
                msg = (f"The build was killed after {el} s: it hit the CPU limit of {CPU_BUDGET_S} s "
                       f"(STUDIO_BUILD_TIMEOUT x cores; more for a design with many parts or poses). Raise it for a large assembly, or cut the work: fewer MOTION steps, "
                       f"cache pose-independent geometry, simpler fillets.")
        elif rc == -_sig.SIGSEGV:
            lim = round(job["mem_bytes"] / 1024 ** 3, 1)
            msg = (f"CAD runner crashed (segfault) after {el} s. OpenCascade usually does this when it runs out of "
                   f"memory under the {lim} GB limit: big assemblies (vendor STEP models, many parts) need more: set "
                   f"{'STUDIO_QUICK_MEM_GB' if quick else 'STUDIO_FULL_MEM_GB'}={2 * lim}. If it still crashes, it is a "
                   f"geometry kernel fault: bisect the program's parts.")
        else:
            msg = f"CAD runner produced no result (exit code {rc} after {el} s)."
        return {"ok": False, "error": msg, "traceback": err_txt[-3000:]}
    res = json.JSONDecoder().raw_decode(text[i + len(RUNNER_RESULT_MARKER):].lstrip())[0]   # (the first object: a
    #   stray line printed after it - a library's message on exit - lost a whole round, Dec 9)
    res["build_s"] = round(time.time() - t0, 2)
    if cold_env:
        res["warm_fallback"] = True
    elif not _cold and ran_warm and not cold_env and any("worker process died" in str(e.get("error", ""))
                                                      for e in res.get("check_errors") or [] if isinstance(e, dict)):
        # a check's own worker died (out of memory, a kernel fault) in the warm build: never worse than before -
        # once more as it always ran (the cold one may report the same, then it is the design's)
        print("[studio] a check worker died in the warm build: once more cold, without the cache", file=sys.stderr)
        res = await build(code, out, quick, flags, _cold=True)
        res["warm_fallback"] = True
    return res


MIN_PASS_MM = 0.3            # a moving printed part passing closer than this rubs
GLUE_UP_MAX = 4              # made parts one clamp-up can hold square (assembly_seq)
GEAR_JAM_MM3 = 0.02          # meshing gears overlapping more than this jam (kinematics.GEAR_JAM_MM3)


def _looks_feedback(res: Dict[str, Any]) -> List[str]:
    """the looks measures (advisory by default): listed after every functional item"""
    problems: List[str] = []
    eb = res.get("edge_breaks") or {}
    for r in eb.get("parts") or []:
        w = r.get("worst") or []
        problems.append(f"Looks: '{r['part']}' has {r['share']:.0%} of its outside edges raw and sharp ({r['sharp_mm']:g} mm"
                        + (f"; longest {w[0]['length']:g} mm at {tuple(w[0]['at'])}" if w else "") + "): it reads as "
                        "saw-cut stock, not a finished part. Break the outside edges: one small family (R0.5-1 or "
                        "0.5 x 45 on small printed / machined parts, R2-3 on hand-sized bodies; pcad.edge_break(part)), "
                        "leave mating faces and pocket rims sharp, and round before cutting holes near an edge.")
    if eb.get("raw_boxes"):
        problems.append(f"Looks: {', '.join(repr(n) for n in eb['raw_boxes'][:6])} "
                        f"{'is a' if len(eb['raw_boxes']) == 1 else 'are'} bare rectangular block(s): shape it to its job "
                        "(a profile, rounds, a draft, ribs where the load goes) or break its edges at the least.")
    if eb.get("small_rounds"):
        problems.append(f"Looks: {', '.join(repr(n) for n in eb['small_rounds'][:6])} "
                        f"{'is a hand-sized part' if len(eb['small_rounds']) == 1 else 'are hand-sized parts'} whose "
                        "biggest round is under 1 mm: from arm's length the corners read square. Round the outline "
                        "corners and the edges people see R2-3 (one family per part); keep the small break for edges "
                        "near holes and mating faces.")
    for st in eb.get("see_through") or []:
        what = "the PCB" if "pcb" in st["part"].lower() else f"'{st['part']}'"
        problems.append(f"Looks: {what} shows through a gap at {tuple(st['at'])} seen from the {st['view']} (about "
                        f"{st['mm2']:g} mm2): a finished product does not show its insides. Close the shell there or "
                        f"cover it (a bezel, a lip, a cap); if it is meant to show, declare HIDDEN_OK = ['{st['part']}'].")
    for sb in res.get("skin_breaks") or []:
        problems.append(f"Looks: something inside breaks through '{sb['part']}''s skin at {tuple(sb['at'])} (a "
                        f"{sb['mm2']:g} mm2 crescent or sliver on the outside): an inside feature - a standoff, boss or "
                        "screw hole - reaches the shell's outer surface. Trim it to the shell's own surface inset by "
                        "0.5-1 mm (intersect it with the shell's loft shrunk by that much).")
    for lg in res.get("ledges") or []:
        problems.append(f"Looks: '{lg['part']}' has {lg['n']} near-flush step(s) on its outer skin ({lg['gap']:g} mm at "
                        f"{tuple(lg['at'])}): two widths that nearly match read as a mistake. Make the faces flush or a "
                        "deliberate step >= 1.2 mm.")
    for sm in res.get("seams") or []:
        problems.append(f"Looks: '{sm['part']}' has {sm['n']} seam line(s) where two faces of one surface meet "
                        f"({sm['length']:g} mm at {tuple(sm['at'])}): a union left the surface split, so the drawing and "
                        "the edge overlay show a line where the part has no edge. Merge with pcad.unify(part); if the line stays, a cut "
                        "or hole ends exactly on that face (tangent to it, or flush with it): move it 0.2 mm or more so it "
                        "clears the face or cuts into it.")
    for rf in res.get("radius_families") or []:
        problems.append(f"Looks: '{rf['part']}' uses {rf['n']} unrelated radius families "
                        f"({', '.join(f'R{r:g}' for r in rf['radii'])}): it reads accidental. Use one family (edge breaks "
                        "one size, the outline radii in proportion).")
    for cx in res.get("near_coaxial") or []:
        problems.append(f"Looks: a {cx['d_a']:g} mm bore in '{cx['a']}' and a {cx['d_b']:g} mm one in '{cx['b']}' are "
                        f"{cx['gap']:g} mm off one axis at {tuple(cx['at'])}: meant to line up and do not (a screw loaded "
                        "sideways, a pin forced in, and it reads as a mistake). Put both on the same axis: take both "
                        "positions from one constant.")
    return problems


def check_feedback(res: Dict[str, Any], looks: bool = False) -> List[str]:
    """Deterministic problems in a model that did build."""
    problems = []
    spec = res.get("spec_report") or {}
    if spec.get("failures"):
        problems += [f"SPEC mismatch: {f}" for f in spec["failures"]]
    if spec.get("error"):
        problems.append(f"NOT CHECKED: {spec['error']} (the SPEC sizes are unverified).")
    n = res.get("model_solid_count")
    is_assembly = len(res.get("parts") or []) > 1
    if n is not None and n > 1 and not is_assembly and not any("solid count" in p for p in problems):
        problems.append(f"The model is {n} separate solids. Features meant to be joined must overlap or touch; "
                        f"genuinely separate parts belong in a `parts` dict.")
    bought = set(res.get("purchased") or [])
    many = {n_ for n_, pr in (res.get("process") or {}).items()      # (many pieces by nature: a board's copper and
            if str(pr).lower().startswith(("pcb", "film", "cable", "fabric"))}   #  pads, a film, a cable bundle)
    split = [(p["name"], p["solids"]) for p in (res.get("parts") or [])
             if isinstance(p, dict) and (p.get("solids") or 1) > 1 and p.get("name") not in bought | many]
    if split and len(res.get("parts") or []) > 1:
        where = []
        for p in res.get("parts") or []:
            if isinstance(p, dict) and p.get("pieces") and p.get("name") in dict(split):
                q = p["pieces"][0]
                where.append(f"{p['name']!r}: smallest piece {q['volume']:g} mm3, {q['size'][0]:g} x {q['size'][1]:g} x "
                             f"{q['size'][2]:g} mm at {tuple(q['center'])}")
        problems.append("Printed part(s) " + ", ".join(f"{n!r} ({k} separate solids)" for n, k in split) + " are not one "
                        "piece: some feature of each floats free of the rest (a gap, often 0.1-2 mm; a tiny piece is "
                        "usually a sliver left by a cut). " + ("; ".join(where) + ". " if where else "")
                        + "Fuse it with an overlap, or make it a separate named part if it really is separate.")
    blocked = res.get("screw_access") or []
    if blocked:
        by: Dict[str, list] = {}                     # every hole, by part (the first five hid 14 of 19, Nov 20)
        for b in blocked:
            stop = " and ".join(sorted({repr(x) for x in b.get("by") or [] if x}))
            by.setdefault(b["part"], []).append(f"d{b['d']:g} at {tuple(b['at'])}" + (f" (blocked by {stop})" if stop else ""))
        eg = "; ".join(f"{p!r}: {', '.join(h)}" for p, h in by.items())
        problems.append(f"{len(blocked)} screw hole(s) have no straight driver access from either end (another part, or the "
                        f"same part, sits within 30 mm along the hole axis): {eg}. Cut a ~6 mm access bore, move the "
                        f"screw, or change the assembly so the screw is driven before the blocking part is fitted: list "
                        f"it in ASSEMBLY (a part left out counts as always there), or build the screw's part with what it "
                        f"holds as a bench sub-assembly (a nested list).")
    seq = res.get("assembly_seq") or {}
    if seq.get("glue_ups") or seq.get("stuck"):
        def _n(g):
            return len([x for x in g if x not in bought]) if isinstance(g, list) else 1
        big = [g for g in seq.get("glue_ups") or [] if _n(g) > GLUE_UP_MAX]
        steps = "; ".join("[" + ", ".join(g) + "] together" if isinstance(g, list) else g for g in seq.get("order") or [])
        fix = ("Make it simpler: knock-down hardware or screws where a joint need not be glued, or declare the "
               "sub-assemblies you glue up first in ASSEMBLY (nested lists) so each clamp-up holds a few parts.")
        if seq.get("glue_ups"):
            problems.append(f"Build order (by straight moves, first to last): {steps}. {len(seq['glue_ups'])} step(s) put "
                            f"several parts in at once (one glue-up / clamp-up each"
                            + (f"; {len(big)} of more than {GLUE_UP_MAX} made parts at once, hard to clamp square before "
                               f"the glue sets" if big else "") + "). " + fix)
        if seq.get("stuck"):
            problems.append(f"{', '.join(repr(x) for x in seq['stuck'])} cannot be put together by any straight move, "
                            f"one at a time or a side at a time: each blocks the others (pegs or dowels running in "
                            f"crossing directions, a part trapped inside). " + fix)
    nm = res.get("nonmanifold_parts") or []
    if nm:
        wh = res.get("nonmanifold_where") or {}
        loc = "; ".join(f"{n!r}: {w['open_edges']} open mesh edges around {tuple(w['at'])} (extent {tuple(w['extent'])})"
                        + (f", on the {', '.join(w['faces'])}" if w.get("faces") else "")
                        for n, w in wh.items() if w)
        if loc:
            problems.append(f"Where the meshes break: {loc}.")
        problems.append(f"Part(s) {', '.join(repr(n) for n in nm)} do not tessellate to a closed mesh (a valid B-rep with a "
                        f"tangent or sliver face, typically where a loft starts exactly on a cylinder or a blend meets a "
                        f"rounded rim), so the collision checks fall back to slow exact geometry. Inset the loft start "
                        f"0.5 mm into the part it grows from, blend before rounding the rim, or use a smaller blend radius.")
    fa = [f for f in (res.get("feature_audit") or []) if f.get("kind") in ("unused hole", "unused cut", "orphan fastener hole")]
    if fa:
        problems.append(f"{len(fa)} feature(s) serve nothing in the model: " + "; ".join(f["why"] for f in fa[:25]) +
                        (f" ... and {len(fa) - 25} more (all in the build JSON's feature_audit)" if len(fa) > 25 else "")
                        + " Every feature must earn its place: remove it, or add what "
                        "it is for (the screw, pin or part it clears or fastens).")
    problems.extend(f"NOT CHECKED: {f['why']} (no hole or cut was audited)." for f in (res.get("feature_audit") or [])
                    if f.get("kind") == "error")
    fi = [f for f in (res.get("feature_audit") or []) if f.get("kind") == "mounting hole"]
    if fi:
        problems.append(f"{len(fi)} screw hole(s) face the outside with nothing modelled on them (mounting holes?): " +
                        "; ".join(f["why"] for f in fi[:3]) + (" ..." if len(fi) > 3 else "") +
                        " Declare each interface (FEATURE_PURPOSE) so a reviewer knows what it is for, or remove it.")
    if [r for r in res.get("loose_screws") or [] if r.get("why")]:
        sw = [r for r in res["loose_screws"] if r.get("why")]
        problems.append(f"{len(sw)} screw(s) sit wrong: " + "; ".join(f"{r['part']} at {tuple(r['at'])}: {r['why']}"
                                                                         for r in sw[:4]) + (" ..." if len(sw) > 4 else "") + ".")
    if [r for r in res.get("loose_screws") or [] if not r.get("why")]:
        ls = [r for r in res["loose_screws"] if not r.get("why")]
        problems.append(f"{len(ls)} screw(s) clamp nothing (each touches fewer than two parts: a head bearing on one, the "
                        f"thread in another or a nut): " + "; ".join(f"{r['part']} at {tuple(r['at'])}" for r in ls[:4]) +
                        (" ..." if len(ls) > 4 else "") + ". Give each a part to clamp (counterbored into it) or remove it.")
    for jc in res.get("join_claims") or []:
        if jc.get("stated"):
            problems.append(f"JOINS says '{jc['a']}' and '{jc['b']}' are held by \"{jc['how']}\": fasteners not "
                            "modelled are not checked for access, length or clash, and do not show. Draw them: the "
                            "screws (pcad.socket_head_screw, at the bolt circle), their clearance and tapped holes.")
            continue
        problems.append(f"JOINS says '{jc['a']}' and '{jc['b']}' are joined by \"{jc['how']}\", but no {jc['kind']} in "
                        "the model touches both: model the fastener (the screws and their holes and bosses, or the tabs "
                        "and what they catch), or say how they are really held.")
    if res.get("thin_parts"):
        problems.append("Paper-thin parts (mean wall under 0.6 mm, a skin, not a part): " +
                        ", ".join(f"{r['part']} ({r['thickness']} mm)" for r in res["thin_parts"][:6]) +
                        ". Make each a closed shell 1.5-2.5 mm thick, joined to what holds it.")
    _fl = [n for n in res.get("floating_parts") or [] if n not in set(res.get("deferred_parts") or [])]
    if _fl:                                          # (a draft round's stand-in cables: routed on the full round)
        problems.append(f"Floating parts: {', '.join(repr(n) for n in _fl)} do not touch the rest of the "
                        f"assembly (nothing within 0.5 mm). Add the support/pin/boss they sit on, or move them into contact.")
    jams = {}
    for m in res.get("motion") or []:
        for g in m.get("gears") or []:
            if g.get("error"):
                jams.setdefault((g["a"], g["b"]), f"GEAR_PAIRS ({g['a']!r}, {g['b']!r}): {g['error']}")
            elif g.get("overlap", 0) > GEAR_JAM_MM3 and (g["a"], g["b"]) not in jams:
                jams[(g["a"], g["b"])] = (f"Gears {g['a']!r} and {g['b']!r} overlap by {g['overlap']:g} mm3 at {m['param']} = "
                                         f"{m['value']:g}: meshing teeth must not overlap at all or they jam (check the "
                                         f"planet phasing / tooth alignment, centre distance, and leave backlash).")
    problems.extend(jams.values())
    for m in res.get("motion") or []:
        if (m.get("min_gap") or {}).get("mm", 9.0) < MIN_PASS_MM and m.get("ok", True):
            g = m["min_gap"]
            problems.append(f"Near miss at {m['param']} = {m['value']:g}: {g['a']!r} passes {g['mm']:g} mm from {g['b']!r}. "
                            f"A printed part needs >= {MIN_PASS_MM:g} mm to pass without rubbing: open the gap there.")
        for d in m.get("deformed") or []:
            problems.append(f"Mechanism: '{d['part']}' changes shape at {m['param']} = {m['value']:g} (volume "
                            f"{d['volume'][0]:g} -> {d['volume'][1]:g} mm3): a rigid part keeps its shape through the "
                            f"motion. Solve the linkage so each link keeps its length (drive it from the actuator), or "
                            f"declare it in FLEX if it really bends (a spring, a TPU flexure).")
        for d in m.get("separated") or []:
            problems.append(f"Mechanism: '{d['a']}' and '{d['b']}' are held together but come {d['gap']:g} mm apart at "
                            f"{m['param']} = {m['value']:g}: the linkage does not close there. Solve the joint positions "
                            f"from the link lengths rather than placing each part on its own.")
        for u in m.get("unchecked") or []:
            problems.append(f"NOT CHECKED at {m.get('param')} = {m.get('value')}: {u}.")
        if m.get("error"):
            problems.append(f"MOTION {m.get('param')}={m.get('value')}: {m['error']}")
        elif not m.get("ok", True):
            problems.append(f"Motion collision at {m['param']} = {m['value']:g}: {m['a']!r} hits {m['b']!r} "
                            f"({m['volume']:g} mm3 overlap). The mechanism must stay clear over the whole MOTION range.")
    for j in res.get("joints") or []:
        if j.get("error"):
            msg = j["error"]
            if "budget" in msg:
                bad = res.get("nonmanifold_parts") or []
                msg = ("NOT CHECKED: the sweep ran out of time" + (f" (parts {', '.join(bad)} do not mesh, so every pose "
                       f"used slow exact geometry: fix those first)" if bad else "") + ". Its range is unverified.")
            problems.append(f"JOINTS entry for {j.get('joint')!r}: {msg}")
        elif not j.get("ok", True):
            verb, unit = ("sliding", "mm") if j.get("type") == "slide" else ("rotating", "deg")
            clear = (f" It is clear up to {j['clear_to']:g} {unit}: narrow the range to that if the mechanism "
                     f"really stops there, otherwise") if j.get("clear_to") is not None else ""
            problems.append(f"Motion collision: {verb} {j['joint']!r} through {j['range'][0]:g}..{j['range'][1]:g} {unit}, "
                            f"{j['part']!r} hits {j['with']!r} at {j['angle']:g} {unit} ({j['volume']:g} mm3 overlap).{clear} "
                            + (lambda o: f"The other way: {o['part']!r} hits {o['with']!r} at {o['angle']:g} {unit}"
                               + (f" (clear to {o['clear_to']:g} {unit})" if o.get("clear_to") is not None else "")
                               + ". " if o else "")(j.get("also"))
                            + f"Add clearance/chamfers or move the part so the mechanism can move.")
        elif (j.get("min_clearance") or {}).get("mm", 9.0) < MIN_PASS_MM:
            c = j["min_clearance"]
            unit = "mm" if j.get("type") == "slide" else "deg"
            problems.append(f"Near miss: rotating/sliding {j['joint']!r}, {c['part']!r} passes {c['mm']:g} mm from "
                            f"{c['with']!r} at {c['at']:g} {unit}. A printed part needs >= {MIN_PASS_MM:g} mm to pass "
                            f"without rubbing (layer lines, elephant's foot, sag): open the gap there.")
    # parts that move against each other must not overlap at all (a sliding/rotating fit cannot be "almost" clear)
    relative = []
    for j in res.get("joints") or []:
        groups = [set(j.get("moving") or [])] + [set(c.get("moving") or []) for c in (j.get("coupled") or [])]
        relative.append(groups)

    def _moves_against(a, b):
        for groups in relative:
            ga = next((i for i, g in enumerate(groups) if a in g), None)
            gb = next((i for i, g in enumerate(groups) if b in g), None)
            if ga != gb:
                return True
        return False

    _dn = set(res.get("deferred_parts") or [])          # (a draft round's stand-in cables: not placed yet)
    for it in [i for i in res.get("interference") or [] if not (isinstance(i, dict) and {i.get("a"), i.get("b")} & _dn)]:
        if (it.get("fraction", 0) <= 0.002 and it.get("volume", 0) > 1.0
                and (it["a"] in bought or it["b"] in bought)):
            # a bought part (servo, bearing, rail) cannot be trimmed to fit: any real overlap means it won't go in
            problems.append(f"Parts '{it['a']}' and '{it['b']}' overlap by {it['volume']:.3g} mm3; one of them is a purchased "
                            f"part, which cannot be cut to fit. Move the printed part clear of it (or pocket it with clearance).")
            continue
        if it.get("fraction", 0) <= 0.002 and it.get("volume", 0) > 0.5 and _moves_against(it["a"], it["b"]):
            problems.append(f"Parts '{it['a']}' and '{it['b']}' move relative to each other (JOINTS) but overlap by "
                            f"{it['volume']:.3g} mm3 in the modelled pose. Moving fits need a real gap (0.2-0.5 mm).")
        if it.get("fraction", 0) > 0.002:
            est = (" (a mesh estimate: the exact recheck ran out of time; flush or close parts often read so, confirm "
                   "before moving anything)") if it.get("unconfirmed") else ""
            where = f" around {tuple(it['at'])}" if it.get("at") else ""
            problems.append(f"Parts '{it['a']}' and '{it['b']}' intersect{where} ({it['volume']:.3g} volume units, "
                            f"{100 * it['fraction']:.1f}% of the smaller part){est}. Mating parts should touch or clear, "
                            f"not overlap; check hole sizes, gear phasing and positions.")
    if res.get("model_inverted_solids"):
        problems.append(f"{res['model_inverted_solids']} solid(s) are inside-out (negative volume), typically from a loft or "
                        f"sweep; booleans with them silently drop geometry. Use pcad.safe_loft(...) or fix_orientation(solid).")
    if res.get("model_is_valid") is False:
        bought = set(res.get("purchased") or [])        # (a bought part's file is its maker's: Damiao's J4310 has two
        bad_all = [p_["name"] for p_ in res.get("parts") or [] if p_.get("is_valid") is False]   # rings OCCT calls
        bad = [n_ for n_ in bad_all if n_ not in bought]                                          # invalid; noted)
        if bad or not bad_all:
            problems.append("The B-Rep is invalid (self-intersection or a failed boolean)"
                            + (f" in {', '.join(repr(n_) for n_ in bad)}" if bad else "") + ". Simplify the failing feature.")

    if n == 0:
        problems.append("The result contains no solid (only faces/wires?). Extrude or revolve sketches into solids.")
    def _short(f):                                   # a rounding that came out much smaller than asked, or partly not at all
        if str(f.get("note") or "").startswith("edge_break"):
            return False                             # pcad.edge_break is a looks step: what it leaves sharp is measured and
                                                     # shown by the looks check (advisory), never a blocking failure (the
                                                     # desk arm's 52 of 65 edges, and gear teeth, blocked whole rounds)
        return f.get("applied", 0) < f.get("edges", 0) or f.get("got", 0) <= 0.5 * f.get("asked", 0)
    bad = [f for f in res.get("fillet_report") or [] if _short(f)]
    if bad:
        skipped = sum(f["edges"] - f["applied"] for f in bad)
        ex = "; ".join((f"line {f['line']} " if f.get("line") else "") + (f"{f['call']} " if f.get("call") else "") +
                       f"R{f['asked']} on {f['edges']} edge(s) -> " + (f"R{f['got']} on {f['applied']}" if f["applied"] else "none") +
                       (f" ({f['note']})" if f.get("note") else "") for f in bad[:4])
        problems.append(f"{len(bad)} rounding call(s) came out much smaller than asked or were skipped ({skipped} edge(s) left sharp): {ex}. "
                        "The part looks boxier than intended. Pick edges that can take that radius (the radius must be smaller "
                        "than the adjacent faces), round before cutting pockets or holes nearby, or use blend_union for seams.")
    for t in res.get("joint_torque") or []:
        if t.get("limit_Nm") is not None and t["max_Nm"] > t["limit_Nm"]:
            problems.append(f"Joint '{t['joint']}' must hold {t['max_Nm']:.2f} N m against gravity (at {t['at_deg']:g} deg, "
                            f"{t['carried_g']:g} g carried) but its TORQUE_LIMIT is {t['limit_Nm']:.2f} N m: move mass "
                            f"toward the axis, counterbalance it, or use a stronger actuator.")
    st = res.get("stance") or {}
    problems.extend(f"NOT CHECKED: STANCE {u}." for u in st.get("unchecked") or [])
    if st.get("error"):
        problems.append(f"STANCE: {st['error']}")
    for jn, lim in (st.get("limits") or {}).items():
        t, case = st["worst"][jn]
        if t > lim:
            problems.append(f"Joint '{jn}' must hold {t:.2f} N m standing ({case}, x{st.get('factor', 1):g} dynamic) but its "
                            f"TORQUE_LIMIT is {lim:.2f} N m: lower the body over the feet, shorten the lever, or use a "
                            f"stronger actuator.")
    for case in st.get("unstable") or []:
        m = (st.get("cg_margin_mm") or {}).get(case)
        problems.append(f"STANCE case {case!r}: the centre of gravity is outside those feet"
                        + (f" ({-m:g} mm beyond the contact area)" if m is not None else "")
                        + ": the robot tips over if it tries to hold that stance statically. Shift the CG over the "
                          "foot (lean with hip roll / widen the foot) or, for a dynamic walker, drop the static case "
                          "and size the leg for the swing and double-support cases.")
    for a in res.get("actuators") or []:
        if a.get("error"):
            problems.append(f"ACTUATORS {a['param']}: {a['error']}")
        for pr in a.get("problems") or []:
            problems.append(f"Actuator for {a['param']!r} ({a.get('model')}) {pr}: pick a stronger/faster actuator, change the "
                            f"lever ratio, or reduce the load.")
    for c in res.get("structure") or []:
        if c.get("error"):
            problems.append(f"STRUCTURE {c.get('part')}: {c['error']}")
        for pr in c.get("problems") or []:
            problems.append(f"Structure of '{c['part']}' ({c.get('material')}): {pr}.")
    for sf in res.get("stacked_faces") or []:
        problems.append(f"Form: '{sf['a']}' and '{sf['b']}' have flat faces {sf['gap_mm']:g} mm apart over {sf['area_mm2']:g} "
                        f"mm2 near {tuple(sf['at'])}: in every view they read as one doubled plate or as parts overlapping, "
                        f"though they do not touch. Make the split deliberate (a >= 3 mm reveal, a step, a chamfer or "
                        f"clearly different outlines) or let them seat on each other.")
    for rq in res.get("require") or []:
        for pr in rq.get("problems") or []:
            problems.append(f"Requirement not met: {pr}.")
    for pr in (res.get("tendons") or {}).get("problems") or []:
        problems.append(f"Tendons: {pr}.")
    for pl in res.get("play") or []:
        for pr in pl.get("problems") or []:
            problems.append(f"Precision of {pl.get('param')}: {pr}. Play: a stiffer drive (metal gears, a higher drive "
                            f"ratio), ball links instead of bent wire, bushings or bearings in the pivots. Coupling: carry "
                            f"the actuator on the stage the other axis moves (nest the axes), or have the controller mix it "
                            f"out and declare PLAY \"compensated\": [axis].")
    for bn, pb in (res.get("pcbs") or {}).items():
        for pr in (pb.get("problems") or [])[:12]:
            problems.append(f"PCB {bn}: {pr}.")
        if len(pb.get("problems") or []) > 12:
            problems.append(f"PCB {bn}: ... and {len(pb['problems']) - 12} more (see the build JSON's pcbs).")
    for pr in (res.get("rocket") or {}).get("problems") or []:
        problems.append(pr if pr.endswith(".") else pr + ".")
    el = res.get("electrical") or {}
    for pr in el.get("problems") or []:
        problems.append(f"Electrical: {pr}.")
    unrouted = [r for r in el.get("routes") or [] if r.get("unrouted")]
    if unrouted:
        problems.append("Electrical: " + ", ".join(f"wire {r['wire']} ({r['declared_mm']:g} mm)" for r in unrouted[:8])
                        + (" is" if len(unrouted) == 1 else " are") + " not routed: give each a \"route\" (points "
                        "through the CAD: along channels, through grommets, a service loop across every moving joint), "
                        "model it with pcad.cable(route, od) as a part, name that part in the wire's \"cable\", and add "
                        "it to FLEX if it crosses a joint. Wiring is designed, not assumed.")
    for r in el.get("routes") or []:
        if r.get("missing_cable"):
            problems.append(f"Electrical: wire {r['wire']} names cable part '{r['missing_cable']}', which is not a part.")
        if r.get("hits"):
            problems.append(f"Electrical: wire {r['wire']} is routed through " + ", ".join(
                f"'{h['part']}' ({h['volume']:g} mm3)" for h in r["hits"]) + ": move its route points, or add a slot, "
                "grommet or clip path for it (list a part it is meant to pass through in the wire's \"through\").")
        if r.get("declared_mm") and r.get("length_mm") and r["length_mm"] > float(r["declared_mm"]) + 5:
            problems.append(f"Electrical: wire {r['wire']} needs {r['length_mm']} mm along its route but is declared "
                            f"{r['declared_mm']} mm long.")
    for pt in res.get("pass_through") or []:
        problems.append(f"Form: bought part '{pt['bought']}' passes through an opening in '{pt['part']}' and sticks out "
                        f"{pt['depth_mm']:g} mm past its outer face at {tuple(pt['at'])} (outward {tuple(pt['normal'])}): "
                        f"an exposed lump, and if it is a connector, a plug and cable with nowhere to go. Cover it (a boss "
                        f"or shroud with a cable channel), recess it, or move the opening; declare connectors in CONNECTORS "
                        f"so their plug path is checked. If it is meant to pass through (an output driving something "
                        f"outside), declare PASS_THROUGH = [['{pt['bought']}', '{pt['part']}', 'why']].")
    fn = res.get("function") or {}
    if fn.get("error"):
        problems.append(f"Function: {fn['error']}")
    for d in fn.get("drives") or []:
        problems.extend(f"Function: {pr}" for pr in d.get("problems") or [])
    problems.extend(f"Function: {pr}" for pr in (fn.get("wheels") or {}).get("problems") or [])
    problems.extend(f"Fastening: {pr}" for pr in (fn.get("attachment") or {}).get("problems") or [])
    problems.extend(f"Function: {b['problem']}" for b in fn.get("ball_joints") or [] if b.get("problem"))
    for b in res.get("boards") or []:
        problems.extend(f"Electronics: {pr}" for pr in b.get("problems") or [])
    problems.extend((res.get("thermal") or {}).get("problems") or [])
    problems.extend((res.get("balance") or {}).get("problems") or [])
    for c in res.get("connectors") or []:
        if c.get("error"):
            problems.append(f"CONNECTORS {c.get('name')}: {c['error']}")
        elif c.get("blocked_by"):
            problems.append(f"Connector '{c['name']}' on '{c.get('part')}': its plug and cable-bend envelope runs into "
                            + ", ".join(f"'{h['part']}' ({h['volume']:g} mm3)" for h in c["blocked_by"])
                            + ": the plug cannot go in or the cable has no way out. Open a channel or move the connector.")
    for jl in res.get("joint_loads") or []:
        if jl.get("error"):
            problems.append(f"Joint loads: {jl['error']}")
        for pr in jl.get("problems") or []:
            problems.append(f"Joint '{jl['joint']}' bearing (x{jl.get('load_factor', 1.5):g} load factor): {pr}: carry the "
                            f"load on a separate bearing / support so the actuator only drives, or pick a bigger one.")
    for b in res.get("bolts") or []:
        if b.get("error"):
            problems.append(f"BOLTS {b.get('name')}: {b['error']}")
        for pr in b.get("problems") or []:
            problems.append(f"Bolted joint '{b.get('name')}' ({b.get('bolts', '?')} x {b.get('size', '?')}): {pr}.")
    for ce in res.get("check_errors") or []:
        problems.append(f"NOT CHECKED: the {ce['check']} check crashed ({ce['error']}), so it found nothing. Fix the "
                        f"harness or its environment (a missing module: pip install -r occ_services/requirements-occ.txt)"
                        f" and build again; do not read this round as clean.")
    sk = res.get("skipped_checks")
    if sk:
        problems.append(f"NOT CHECKED: this model has {sk['parts']} parts, over the {sk['limit']}-part limit of the "
                        f"assembly checks ({', '.join(sk['checks'])}): nothing above says those are clean. Merge "
                        f"parts that are one piece (fasteners of a kind into one part per joint), or raise "
                        f"PROMETHEUS_MAX_CHECK_PARTS.")
    cnc = res.get("cnc") or {}
    if isinstance(cnc, dict) and cnc.get("error"):
        problems.append(str(cnc["error"]))
    for n, r in (cnc.items() if isinstance(cnc, dict) else []):
        if n == "error" or not isinstance(r, dict):
            continue
        for note in r.get("notes") or []:
            problems.append(f"Machined part {n!r} (CNC): {note}.")
    sup = res.get("support") or {}
    if sup.get("error"):
        problems.append(str(sup["error"]))
    req = float(sup.get("required_mm", 0.0) or 0.0)
    worst = None
    if "margin_mm" in sup:
        worst = (sup["margin_mm"], "the modelled pose")
    for m in res.get("motion") or []:
        s_ = m.get("support")
        if m.get("support_skip"):
            continue                                     # a MOTION declared "support": False (a swing-leg check)
        if s_ and "margin_mm" in s_ and (worst is None or s_["margin_mm"] < worst[0]):
            worst = (s_["margin_mm"], f"{m['param']} = {m['value']:g}")
    if worst is not None and worst[0] < req:
        problems.append(f"Standing stability: the centre of gravity is {worst[0]:g} mm "
                        f"{'inside' if worst[0] >= 0 else 'OUTSIDE'} the feet's support polygon at {worst[1]} "
                        f"(SUPPORT asks >= {req:g} mm): it tips over. Lower or move the heavy parts (battery) over the "
                        f"feet, widen / lengthen the feet, or limit that pose.")
    for m in res.get("choices_missing") or []:
        problems.append(f"System requirements: {m}. Before picking parts, say what this device needs and choose what "
                        "good builds of it use: CHOICES = {\"drive motors\": {\"needs\": \"no backlash, catch torque "
                        "0.03 N m at 15 deg\", \"pick\": \"GM2804 gimbal BLDC, direct drive, FOC\", \"over\": \"N20 "
                        "gearmotor: cheaper, but 1-3 deg backlash makes it jitter\"}, ...} (actuators, power, "
                        "controller, and any other part that sets the performance).")
    pm = res.get("process_missing") or []
    if pm:
        problems.append("Metal part(s) with no PROCESS: " + ", ".join(f"{d['part']!r} ({d['material']})" for d in pm)
                        + ". With none declared a part counts as 3D printed (the bed check, fab_pack, the viewer). "
                        "Declare how each is made: PROCESS = {name: \"sheet\" | \"laser\" | \"waterjet\" | \"cnc2\" | "
                        "\"cnc3\" | \"turned\" | \"cast\"}, or list a bought one in PURCHASED.")
    for b in res.get("bed_fit") or []:
        if b.get("fits") == "no":
            sz = " x ".join(f"{v:g}" for v in b["size"])
            problems.append(f"Printed part {b['part']!r} ({sz} mm, tightest box) does not fit the {b['bed'][0]:g} x "
                            f"{b['bed'][1]:g} x {b['bed'][2]:g} mm print bed (PRINT_BED) in any orientation, not even "
                            f"across the diagonal: split it with a joint (dovetail, bolted lap) or shorten it.")
    for t in res.get("motion_load") or []:
        hold = t.get("max_net", t["max"])            # what is left for friction / the actuator after the springs
        if t.get("friction") is not None and hold > t["friction"]:
            at = t.get("net_at", t["at"])
            problems.append(f"MOTION '{t['param']}' will not stay put: gravity{' minus the SPRINGS' if 'max_net' in t else ''} "
                            f"leaves {hold:.3f} {t['unit']} (between {at[0]:g} and {at[1]:g}) but FRICTION holds only "
                            f"{t['friction']:.3f}: re-size or re-anchor the springs, or add friction.")
        if t.get("limit") is not None and hold > t["limit"]:
            problems.append(f"MOTION '{t['param']}' needs {hold:.3f} {t['unit']} to hold (between {t['at'][0]:g} and "
                            f"{t['at'][1]:g}, gravity{' net of the SPRINGS' if 'max_net' in t else ''}, by virtual work over "
                            f"the re-built poses) but its TORQUE_LIMIT is {t['limit']:.3f}: counterbalance it or add friction "
                            f"/ a stronger actuator.")
    imported = set(res.get("imported") or [])
    if imported:                                     # the owner's assembly as it came: notes, not this design's problems
        keep, notes = [], []
        for pr in problems:
            names = re.findall(r"'([^']+)'", pr)
            names = [n_ for n_ in names if n_ in imported or n_ in {p_.get("name") for p_ in res.get("parts") or []}]
            own = pr.startswith(("Fastening:", "Printed part(s)", "Where the meshes break", "Part(s) ")) and names \
                and names[0] in imported
            if names and (all(n_ in imported for n_ in names) or own):
                notes.append(pr)
            else:
                keep.append(pr)
        res["imported_notes"] = notes
        problems = keep
    # the looks measures (advisory by default) only when asked: check_plan.split asks (agent_build, the check matrix,
    # the viewer show them as advisory); the app's repair loops do not, so they never spend a repair turn on them
    # (blocks, so never left out with the looks: a box hides the real tab holes, cable exit and clearances)
    off = res.get("off_library") or {}
    if off:
        problems.append(f"Not from the parts library: bought part(s) {', '.join(f'{n!r} ({w})' for n, w in list(off.items())[:8])}"
                        f"{' ...' if len(off) > 8 else ''} in the SolidCraft design. Insert the real part by its code from "
                        "the harness's library (`python -m cad_bench.sc_library list`: SG90, SHCS-M3X10, BEARING-608 ...), "
                        "not SolidCraft's own parts or a drawn box / cylinder.")
    si = res.get("stand_ins") or []
    if si:
        problems.append(f"Stand-in: bought part(s) {', '.join(repr(r['part']) + ' ' + 'x'.join(f'{v:g}' for v in r['size']) for r in si[:6])} "
                        f"{'is a' if len(si) == 1 else 'are'} bare box(es), a stand-in that renders as a grey block: use the "
                        "catalogue part (occ_services/boards.py board(...), pcad) or model it from the maker's drawing "
                        "(radii, connectors, labels, the real outline).")
    return problems + (_looks_feedback(res) if looks else [])


COLOR_VIEWS = [("iso", (1.0, -1.2, 0.8)), ("iso back", (-1.0, 1.2, 0.8)), ("side (-Y)", (0.02, -1.0, 0.05)),
               ("top", (0.02, -0.05, 1.0)), ("end (+X)", (1.0, 0.02, 0.05)), ("from below", (0.9, -1.0, -0.8))]


def views_color_sheet(pm, purchased=(), size: int = 560):
    """Six colour views in a 3 x 2 sheet, every part in its own contrasting colour (bought parts dark), each labelled."""
    from PIL import Image, ImageDraw
    from .render_mesh import ColorScene
    scene = ColorScene(pm, purchased=purchased)          # (concatenated once, drawn six times: as color_render draws)

    def one(view):
        label, d = view
        im = scene.render(direction=d, size=size, crop=False).convert("RGB")
        ImageDraw.Draw(im).text((10, 8), label, fill=(40, 40, 40))
        return im
    ims = [one(v) for v in COLOR_VIEWS]
    w, h = ims[0].size
    sheet = Image.new("RGB", (3 * w, 2 * h), "white")
    for k, im in enumerate(ims):
        sheet.paste(im, ((k % 3) * w, (k // 3) * h))
    return sheet


FASTENER_RE = re.compile(r"(screw|bolt|nut|washer|insert|rivet|dowel|pin_)", re.I)
CLOSEUP_VIEWS = [("from above", (1.0, -1.2, 0.9)), ("from below", (0.9, -1.0, -0.9))]


def closeup_sheet(pm, purchased=(), n_max: int = 4, pad: float = 18.0, size: int = 480):
    """Zoomed views of each bought part's interface with the designed parts (the biggest n_max bought parts that touch a
    designed part; fasteners skipped): every mesh is clipped to the bought part's box + pad, so nothing in front hides
    the joint, then seen from above and below. A connector poking through a floor or a boss off by a millimetre is a
    few pixels in the whole-model views and plain here. Returns (sheet, [bought part names]) or (None, [])."""
    import numpy as np
    from PIL import Image, ImageDraw
    from .render_mesh import _own_face_rgb, color_render
    bought = set(purchased)
    box = {name: np.asarray(m.bounds, float) for name, m in pm}
    designed = [n for n in box if n not in bought]
    if not designed:
        return None, []

    def touches(a, b, tol=1.0):
        return bool(np.all(box[a][0] - tol <= box[b][1]) and np.all(box[b][0] - tol <= box[a][1]))
    cands = [n for n in box if n in bought and not FASTENER_RE.search(n) and any(touches(n, d) for d in designed)]
    cands = sorted(cands, key=lambda n: -float(np.prod(box[n][1] - box[n][0])))[:n_max]
    rows = []
    for n in cands:
        lo, hi = box[n][0] - pad, box[n][1] + pad
        clipped = []
        for name, m in pm:
            if np.any(box[name][1] < lo) or np.any(box[name][0] > hi):
                continue
            c = m
            own = _own_face_rgb(m)
            if own is not None:                      # (a board in its own colours: slice_plane drops them, so each
                import trimesh                       #  colour is clipped on its own and coloured again)
                pieces, fcs = [], []
                for col in np.unique(own, axis=0):
                    q = m.submesh([np.flatnonzero(np.all(own == col, axis=1))], append=True)
                    for ax in range(3):
                        for sgn, v in ((1.0, lo[ax]), (-1.0, hi[ax])):
                            if q is None or len(q.faces) == 0:
                                break
                            nrm, o = np.zeros(3), np.zeros(3)
                            nrm[ax], o[ax] = sgn, v
                            q = q.slice_plane(o, nrm)
                    if q is not None and len(q.faces):
                        pieces.append(q)
                        fcs.append(np.tile(np.append(col, 255).astype(np.uint8), (len(q.faces), 1)))
                if pieces:
                    c = trimesh.util.concatenate(pieces)
                    c.visual = trimesh.visual.ColorVisuals(c, face_colors=np.concatenate(fcs))
                    clipped.append((name, c))
                continue
            try:
                for ax in range(3):
                    for sgn, v in ((1.0, lo[ax]), (-1.0, hi[ax])):
                        nrm = np.zeros(3)
                        nrm[ax] = sgn
                        o = np.zeros(3)
                        o[ax] = v
                        c = c.slice_plane(o, nrm)
                        if c is None or len(c.faces) == 0:
                            raise ValueError
            except Exception:
                continue
            clipped.append((name, c))
        if len(clipped) < 2:
            continue
        ctr, ext = (lo + hi) / 2, 0.8 * float(np.linalg.norm(hi - lo))
        ims = []
        for label, d in CLOSEUP_VIEWS:
            im = color_render(clipped, purchased=purchased, direction=d, size=size, frame=(ctr, ext), crop=False).convert("RGB")
            ImageDraw.Draw(im).text((10, 8), f"{n} - {label}", fill=(40, 40, 40))
            ims.append(im)
        rows.append((n, ims))
    if not rows:
        return None, []
    w, h = rows[0][1][0].size
    sheet = Image.new("RGB", (2 * w, len(rows) * h), "white")
    for r, (_, ims) in enumerate(rows):
        for c, im in enumerate(ims):
            sheet.paste(im, (c * w, r * h))
    return sheet, [n for n, _ in rows]


def schematic_png(res: Dict[str, Any], out: Path, title: str = "") -> Optional[str]:
    """out/schematic.png from the electrical report (when the program declares ELECTRICAL)."""
    el = res.get("electrical") or {}
    if not el.get("graph"):
        return None
    try:
        from .electrical import schematic
        im = schematic(el, title=(title + " - wiring") if title else "")
        if im is None:
            return None
        im.save(out / "schematic.png")
        return "schematic.png"
    except Exception as e:
        print(f"[studio] schematic skipped: {e}")
        return None


def render_outputs(out: Path, title: str = "", parts: Optional[List[Dict[str, Any]]] = None,
                   purchased: Optional[List[str]] = None, colors: Optional[Dict[str, Any]] = None,
                   explode: Optional[Dict[str, Any]] = None, drawings: bool = True) -> Dict[str, str]:
    """Drawing + view sheet from the exported STL (+ an exploded view for assemblies). Returns {kind: filename}.
    ``colors`` = the program's COLORS scheme for the colour render. ``drawings=False`` (a quick round) leaves out
    the drawing sheet and its PDF: they are not among the views a round is reviewed by, and took 38 s of a small
    gripper's 90 s of renders (Dec 5); the full tier and --drawings still make them."""
    from .render_mesh import contact_sheet, load_mesh, render_drawing
    stl = out / "model.stl"
    if not stl.exists():
        return {}
    mesh = load_mesh(str(stl))
    from .render_mesh import render_view, drawing_sheet, save_pdf
    files = {**({"drawing": "drawing.png"} if drawings else {}), "views": "views.png", "thumb": "thumb.png"}
    glbs = [(p["name"], out / p["glb"]) for p in (parts or []) if p.get("glb") and (out / p["glb"]).exists()]
    pm = None
    try:
        from .printability import load_glb_part
        pm = [(n, load_glb_part(str(g))) for n, g in glbs] if len(glbs) > 1 else [("model", mesh)]
    except Exception as e:
        print(f"[studio] colour render skipped: {e}")

    # the sheets are independent: drawn at once in threads (the compiled rasteriser serialises itself and uses every
    # core; the rest - edge visibility, hole analysis, PIL drawing - overlaps). The same pictures as one after another.
    def _drawing():
        render_drawing(mesh, size=1100, title=title).save(out / "drawing.png")

    def _views():
        contact_sheet(mesh, views=("iso", "iso_back", "front", "top", "right", "iso_below"),
                      size=520).save(out / "views.png")     # big enough to see a small ear or gap
        render_view(mesh, "iso", size=360).save(out / "thumb.png")

    def _colour():
        from .render_mesh import color_render
        color_render(pm, purchased=purchased or (), size=1000,
                     colors={k: tuple(v) for k, v in (colors or {}).items()} or None).save(out / "render.png")
        files["render"] = "render.png"
        if len(pm) > 1:                                  # colour multi-view: every part its own colour, six angles,
            views_color_sheet(pm, purchased or ()).save(out / "views_color.png")   # so seams, gaps and overlaps show
            files["views_color"] = "views_color.png"

    def _closeups():
        if len(pm) > 1:
            sheet, _ = closeup_sheet(pm, purchased or ())       # each bought part's interface, zoomed in
            if sheet is not None:
                sheet.save(out / "closeups.png")
                files["closeups"] = "closeups.png"

    def _exploded():
        if len(glbs) > 1:
            from .render_mesh import exploded_view
            ex = pm if pm is not None and len(pm) == len(glbs) else [(n, load_glb_part(str(g))) for n, g in glbs]
            exploded_view(ex, size=1000, offsets=explode).save(out / "exploded.png")     # (exploded_view moves copies: pm as loaded)
            files["exploded"] = "exploded.png"

    from concurrent.futures import ThreadPoolExecutor
    jobs = ([("drawing", _drawing)] if drawings else []) + [("views", _views)] + ([("colour render", _colour), ("closeups", _closeups),
                                                            ("exploded view", _exploded)] if pm is not None else [])
    with ThreadPoolExecutor(max_workers=int(os.environ.get("RENDER_THREADS", len(jobs)))) as ex:
        for (what, _fn), fut in [(j, ex.submit(j[1])) for j in jobs]:
            try:
                fut.result()
            except Exception as e:
                print(f"[studio] {what} skipped: {e}")
    if not drawings:
        return files
    if len(glbs) <= 1 and (out / "model.step").exists():
        # one part: the drawing is the exact B-rep engineering sheet (Ø / R callouts, hole ordinates, scale, PDF)
        try:
            import build123d as bd
            from .part_drawing import part_drawing
            info = part_drawing(bd.import_step(str(out / "model.step")), title or "part", out / "drawing",
                                date=time.strftime("%Y-%m-%d"))
            if info.get("pdf"):
                files["drawing_pdf"] = "drawing.pdf"
                return files
        except Exception as e:
            print(f"[studio] B-rep drawing skipped, using the mesh drawing: {e}")
            render_drawing(mesh, size=1100, title=title).save(out / "drawing.png")
    try:
        save_pdf(drawing_sheet(mesh, title=title, date=time.strftime("%Y-%m-%d")), str(out / "drawing.pdf"))
        files["drawing_pdf"] = "drawing.pdf"
    except Exception as e:
        print(f"[studio] drawing PDF skipped: {e}")
    return files


def _png_b64(path: Path) -> str:
    return base64.b64encode(path.read_bytes()).decode()


# ---------------------------------------------------------------------------
# LLM
# ---------------------------------------------------------------------------

class NoLLM(RuntimeError):
    pass


def _client():
    if not os.getenv("ANTHROPIC_API_KEY"):
        raise NoLLM("ANTHROPIC_API_KEY is not set on the backend, so Studio can't call the model. "
                    "Set it in .env, or use code mode to build your own build123d code.")
    from anthropic import AsyncAnthropic
    return AsyncAnthropic(api_key=os.getenv("ANTHROPIC_API_KEY"))


def _model() -> str:
    return os.getenv("STUDIO_MODEL_NAME") or os.getenv("ANTHROPIC_MODEL_NAME") or "claude-opus-5-5"


async def _ask(client, system: str, messages: List[Dict[str, Any]], max_tokens: int = 16000) -> str:
    """One model turn (genloop.ask: streamed, prompt-cached, timed into the job's trace). Label calls with
    ``with llm_call("purpose"):`` around them."""
    return await genloop.ask(client, system, messages, max_tokens, _model())


CRITIC_SYSTEM = """You are a meticulous mechanical design reviewer. You get a design request and renders of the CAD model that was built for it (shaded views and a dimensioned third-angle drawing). Judge whether the model satisfies the request: every requested feature present, placed and sized as stated, correct overall dimensions, sensible proportions, nothing floating or missing.

Then review it as the engineer who has to build and use it:
- Is every part properly SUPPORTED? For each part, what carries it and through what section; flag anything cantilevered off a
  thin sliver, held only by friction or a tiny fused overlap, or loaded across 3D-print layers where it could split.
- Does it physically work? What holds every part in place; can anything fall out, slide off or drop under gravity (including a backdriven, unpowered mechanism); is there a load path from every loaded feature to the mount; can every moving part actually move and every part actually be assembled (screw access, insertion direction)?
- Are functional surfaces right for their job (e.g. gripper fingers need compliant or ridged contact surfaces that conform to objects, not flat bars; bearings need seats; screws need holes)?
- Does it look like a finished product, made by an engineer with decades of experience, at first glance? Outside edges broken consistently (one radius family) rather than raw saw-cut boxes; main members visibly sized for their loads and secondary parts lighter; bosses, ribs and walls of believable proportion; real-looking bought parts (a battery, board or motor drawn as a bare box is a defect); one or two screw sizes, counterbored or on bosses; a product palette (one body colour, one dark, one sparing accent) rather than toy primaries on every part.
- Read every line of every drawing: each hole, slot, pocket, step and edge must have a job you can name (a screw, a pin, a clearance, a driver path, a mating face). Flag any feature you cannot justify, and any near-flush step or seam that shows two bodies stuck together.

Reply with JSON only: {"pass": true|false, "issues": ["specific, actionable issue with the fix", ...]}, most important first. Only list real defects you can see: functional ones first, then defects of the finish (raw saw-cut edges, a stand-in box for a bought part, toy primaries on every part, a near-flush step), which alone do not fail the model; leave out matters of taste beyond those. Pass if the model is a faithful interpretation that would physically work."""


async def _critique(client, prompt: str, out: Path, references: Optional[List[Dict[str, str]]] = None,
                    res: Optional[Dict[str, Any]] = None) -> Tuple[bool, List[str]]:
    content: List[Dict[str, Any]] = [{"type": "text", "text": f"Request: {prompt or '(reconstruct the part in the reference images)'}"}]
    if references:
        # Side-by-side comparison against the user's own sketch/drawing/photo was the single most useful
        # signal in image-to-CAD benchmarking (BenchCAD 2 T3), so the reviewer sees the references first.
        content.append({"type": "text", "text": "Reference image(s) the model must match:"})
        for img in references[:4]:
            content.append({"type": "image", "source": {"type": "base64", "media_type": img.get("media_type", "image/png"), "data": img["data"]}})
        content.append({"type": "text", "text": "Compare feature by feature: silhouette, proportions, every hole/slot/boss, which side each feature is on. Renders of the built model follow."})
    else:
        content.append({"type": "text", "text": "Renders of the built model follow."})
    for f in ("render.png", "views.png", "drawing.png", "exploded.png"):
        p = out / f
        if p.exists():
            content.append({"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _png_b64(p)}})
    # the dimensioned sheet of each unique printed part: an assembly view hides the lines that give a part away
    # (an unexplained hole, a step, a seam), a part sheet shows every one of them
    try:
        if res is not None and not (out / "result.json").exists():      # mid-generation: the part sheets need the parts list
            (out / "result.json").write_text(json.dumps(res))
        with span("part_sheets"):
            sheets = [p for p in await asyncio.to_thread(_polish_sheets, out.name, 4) if p.name.startswith("dwg_")]
    except Exception:
        sheets = []
    if sheets:
        content.append({"type": "text", "text": "Part drawings (one sheet per unique printed part):"})
        for p in sheets:
            content.append({"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _png_b64(p)}})
    with llm_call("critique", cache_tail=False):
        text = await _ask(client, CRITIC_SYSTEM, [{"role": "user", "content": content}], max_tokens=1500)
    m = re.search(r"\{.*\}", text, re.S)
    try:
        data = json.loads(m.group(0)) if m else {}
    except Exception:
        data = {}
    return bool(data.get("pass", True)), [str(i) for i in data.get("issues", [])][:8]


# ---------------------------------------------------------------------------
# Pipeline
# ---------------------------------------------------------------------------

def _event(kind: str, **data) -> str:
    return f"data: {json.dumps({'type': kind, **data})}\n\n"


def _result_payload(job_id: str, code: str, res: Dict[str, Any], renders: Dict[str, str], **extra) -> Dict[str, Any]:
    files = {}
    for key, name in (("glb", "model.glb"), ("step", "model.step"), ("stl", "model.stl")):
        if (job_dir(job_id) / name).exists():
            files[key] = artifact_url(job_id, name)
    for k, name in renders.items():
        files[k] = artifact_url(job_id, name)
    return {
        "job_id": job_id,
        "code": code,
        "params": extract_params(code),
        "files": files,
        "parts": [{"name": p["name"], "glb": artifact_url(job_id, p["glb"]) if p.get("glb") else None,
                   "step": artifact_url(job_id, p["step"]) if p.get("step") else None, "bbox": p.get("bbox"),
                   "purchased": p["name"] in (res.get("purchased") or []),
                   "material": (res.get("materials") or {}).get(p["name"])}
                  for p in (res.get("parts") or [])],
        "measure": {"size": res.get("model_bbox"), "volume": res.get("model_volume"),
                    "solids": res.get("model_solid_count"), "valid": res.get("model_is_valid"),
                    "build_s": res.get("build_s")},
        "spec_report": res.get("spec_report"),
        "printability": res.get("printability"),
        "joints": res.get("joints"),
        "motion": list(dict.fromkeys(m.get("param") for m in res.get("motion") or [] if isinstance(m, dict) and m.get("param") != "?")),
        "mass": {k: v for k, v in (res.get("mass") or {}).items() if k != "parts"} or None,
        "part_signatures": part_signatures(res),
        **extra,
    }


async def build_and_render(job_id: str, code: str, title: str = "") -> Tuple[Dict[str, Any], Dict[str, str]]:
    res = await build_job(job_id, code)
    renders = await render_job(job_id, res, title)
    await printability_job(job_id, res)
    return res, renders


async def build_job(job_id: str, code: str) -> Dict[str, Any]:
    """Clear the job dir, write model.py and build (full tier). The renders are separate (render_job) so the
    generation loop can draw them while the model is already writing its repair."""
    out = job_dir(job_id)
    for f in out.glob("*"):
        if f.is_file():
            f.unlink()
    (out / "model.py").write_text(code)
    with span("build") as rec:
        res = await build(code, out)
        rec.update(ok=bool(res.get("ok")), parts=len(res.get("parts") or []))
    return res


_BUILDING: Dict[str, "asyncio.Task"] = {}


def restore_job_files(job_id: str, backup: Path) -> None:
    """_restore now, or (a build still writing into the job dir) as soon as that build ends."""
    t = _BUILDING.get(job_id)
    if t is None or t.done():
        _restore(job_id, backup)
        return

    def later(_):
        _BUILDING.pop(job_id, None)
        _restore(job_id, backup)
    t.add_done_callback(later)


async def build_job_events(job_id: str, code: str) -> AsyncGenerator[Tuple[str, Any], None]:
    """build_job, streamed: ("geometry", {"parts": [{name, glb}], "t": s}) as soon as the runner has exported every
    part's GLB (its events_path stream: the checks are still running), then ("result", res)."""
    out = job_dir(job_id)
    for f in out.glob("*"):
        if f.is_file() and f.name != "result.json":     # kept: the job stays readable while an edit builds
            f.unlink()
    (out / "model.py").write_text(code)
    ev = out / ".build_events.jsonl"
    t0 = time.time()
    task = asyncio.create_task(build(code, out, flags={"events_path": str(ev)}))
    _BUILDING[job_id] = task                    # a consumer that stops early restores files only after it ends
    sent, pos = False, 0
    try:
        while True:
            done = task.done()
            if not sent and ev.exists():
                with open(ev) as fh:
                    fh.seek(pos)
                    chunk = fh.read()
                lines = chunk.split("\n")
                pos += len(chunk) - len(lines[-1])
                for line in lines[:-1]:
                    try:
                        rec = json.loads(line)
                    except ValueError:
                        continue
                    if rec.get("event") == "geometry":
                        sent = True
                        record("build:geometry", t0)
                        yield "geometry", {"parts": [{"name": q.get("name"), "glb": artifact_url(job_id, q["glb"])}
                                                     for q in rec.get("parts") or [] if q.get("glb")],
                                           "t": rec.get("t")}
                        break
            if done:
                break
            await asyncio.wait({task}, timeout=0.25)
        res = task.result()
    finally:
        # a consumer gone mid-build (a disconnect, a newer edit): cancel it; build() kills the warm job or the cold
        # runner on cancel, so it stops writing into the job dir at once (restore_job_files waits for the task)
        if not task.done():
            task.cancel()
        elif _BUILDING.get(job_id) is task:
            _BUILDING.pop(job_id, None)
    record("build", t0, ok=bool(res.get("ok")), parts=len(res.get("parts") or []))
    yield "result", res


async def render_job(job_id: str, res: Dict[str, Any], title: str = "") -> Dict[str, str]:
    if not res.get("ok"):
        return {}
    with span("render"):
        return await asyncio.to_thread(render_outputs, job_dir(job_id), title, res.get("parts"), res.get("purchased"))


async def printability_job(job_id: str, res: Dict[str, Any]) -> None:
    """res["printability"]: the print report of a built job (one part, or the printed parts of an assembly)."""
    out = job_dir(job_id)
    if res.get("ok") and (out / "model.stl").exists():
        with span("printability"):
            try:
                from .printability import report as print_report, assembly_report, load_glb_part
                bought = set(res.get("purchased") or [])
                vendor = re.compile(r"(servo|motor|bearing|screw|bolt|nut|washer|insert|magnet|spring|pcb|board|battery)", re.I)
                part_glbs = [(p["name"], out / p["glb"]) for p in (res.get("parts") or [])
                             if p.get("glb") and p["name"] not in bought and not (not bought and vendor.search(p["name"]))]
                if len(part_glbs) > 1:
                    meshes = [(n, load_glb_part(str(g))) for n, g in part_glbs if g.exists()]
                    res["printability"] = await asyncio.to_thread(assembly_report, meshes)
                else:
                    res["printability"] = await asyncio.to_thread(print_report, str(out / "model.stl"))
            except Exception as e:
                res["printability"] = {"error": str(e)[:200]}


async def clarify(prompt: str, images: Optional[List[Dict[str, str]]] = None) -> List[str]:
    """At most two questions whose answers would most change the model ([] when the request is clear)."""
    from .ai_prompts_v2 import CLARIFY_SYSTEM, clarify_message
    client = _client()
    content: List[Dict[str, Any]] = [{"type": "text", "text": clarify_message(prompt)}]
    for img in images or []:
        content.append({"type": "image", "source": {"type": "base64", "media_type": img.get("media_type", "image/png"), "data": img["data"]}})
    with llm_call("clarify", cache_tail=False, model=os.getenv("STUDIO_CLARIFY_MODEL") or None):
        text = await _ask(client, CLARIFY_SYSTEM, [{"role": "user", "content": content}], max_tokens=600)
    m = re.search(r"\{.*\}", text, re.S)
    try:
        qs = json.loads(m.group(0)).get("questions", []) if m else []
    except Exception:
        qs = []
    qs = [str(q).strip() for q in qs if str(q).strip()]
    if images and not _has_dimension(prompt):
        # a picture without any dimension: the overall size is the cheapest, most valuable answer (on the photo
        # benchmark, the 3 overall dimensions close ~40 % of the gap between one photo and a full drawing)
        qs = [q for q in qs if not re.search(r"\b(size|dimension|how (big|large|long|wide|tall))", q, re.I)]
        qs = [SIZE_QUESTION] + qs
    return qs[:2]


SIZE_QUESTION = "What is its overall size: length x width x height in mm (roughly is fine)?"


def _has_dimension(text: str) -> bool:
    return bool(re.search(r"\d+(\.\d+)?\s*(mm|cm|m\b|in\b|inch|\")", text or "", re.I))


IDEAS_SYSTEM = """You are the research engineer on a robotics / product hardware team at a frontier lab. A separate critic checks
for defects; your job is different: look at the design as a whole and propose better ENGINEERING DIRECTIONS, the way a
top mechanical engineer would (example of the calibre wanted: "replace the rack-and-pinion gripper with a crank and two
links driving jaws on a linear rail: no protruding racks, stiff rail carries side loads, symmetric motion").

You get the request, renders of the current model and its build123d program. Propose 2-4 directions. Consider: a different
mechanism or architecture, bought components that do the job better (linear guides, bearings, springs, inserts), load paths
and supports (bearing-supported outputs, closed box sections), where ribs / gussets / fillets actually pay off (give rib
thickness and spacing), part splits that make printing and assembly easier, and the user's interaction with the object.
For each: what to change (concrete, with dimensions), the trade-offs (mass, stiffness, cost, part count, printability,
complexity), and whether you recommend it. Reply with JSON only:
{"ideas": [{"title": "...", "change": "instruction a CAD engineer can apply directly", "tradeoffs": "...",
"recommended": true|false}]} (recommended first)."""


async def ideas(job_id: str) -> List[Dict[str, Any]]:
    """Engineering directions for an existing job (the design team's research role). Each has a ready-to-apply
    'change' instruction for /studio/edit."""
    client = _client()
    prev: Dict[str, Any] = {}
    rp = job_dir(job_id) / "result.json"
    if rp.exists():
        prev = json.loads(rp.read_text())
    code = load_code(job_id)
    content: List[Dict[str, Any]] = [{"type": "text", "text": f"Request: {prev.get('prompt') or '(see program)'}\n\nProgram:\n```python\n{code[:24000]}\n```"}]
    for f in ("render.png", "views.png", "exploded.png"):
        p = job_dir(job_id) / f
        if p.exists():
            content.append({"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _png_b64(p)}})
    with llm_call("ideas", cache_tail=False):
        text = await _ask(client, IDEAS_SYSTEM, [{"role": "user", "content": content}], max_tokens=3000)
    m = re.search(r"\{.*\}", text, re.S)
    try:
        items = json.loads(m.group(0)).get("ideas", []) if m else []
    except Exception:
        items = []
    out = []
    for it in items[:4]:
        if isinstance(it, dict) and it.get("change"):
            out.append({"title": str(it.get("title", ""))[:120], "change": str(it["change"])[:1500],
                        "tradeoffs": str(it.get("tradeoffs", ""))[:600], "recommended": bool(it.get("recommended"))})
    return out


DRAFT_NOTE = ("\n\nDRAFT STAGE (drawing first): the user will check the dimensioned drawing of this draft and confirm "
              "or change its key dimensions before the part is detailed. Model only the main masses and the features "
              "that fix the design: overall envelope, walls, main holes/bores and their positions, mating interfaces, "
              "joint axes. Make EVERY such dimension a top-level UPPER_CASE parameter with a comment in plain words "
              "(e.g. `WALL = 2.5  # side wall thickness`). No fillets, text, ribs or small cosmetic features yet.")
DETAIL_INSTRUCTION = ("Detail this confirmed draft into the finished design. The user checked the drawing and confirmed "
                      "the current parameter values: keep every one of them exactly. Add what a professional part needs: "
                      "fillets and smooth transitions on external edges, chamfers, fastener holes/counterbores and bosses, "
                      "ribs where loads need them, clearances on moving fits, and any small features the request implies.")


async def resolve_reply(client, messages: List[Dict[str, Any]], text: str, old_code: str,
                        purpose: str = "repair") -> Tuple[str, str]:
    """The program a reply asks for: its SEARCH/REPLACE blocks applied to ``old_code`` or its full ```python block.
    When blocks do not apply, one more turn asks for the complete program (``messages`` grows by that exchange).
    Returns (code, final reply text); code is "" when the model returned neither."""
    code, errs = genloop.code_from_reply(text, old_code, extract_code)
    if code or not errs:
        return code, text
    messages.extend([{"role": "assistant", "content": text},
                     {"role": "user", "content": "These edit blocks did not apply to the current code:\n- " + "\n- ".join(errs)
                      + "\n\nReturn the COMPLETE corrected program in one ```python block (no edit blocks)."}])
    with llm_call(purpose + ":full"):
        text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, list(messages))
    return extract_code(text), text


async def generate_stream(prompt: str, images: Optional[List[Dict[str, str]]] = None,
                          critique: Optional[bool] = None, draft: bool = False) -> AsyncGenerator[str, None]:
    """SSE stream: stage -> ... -> result | error."""
    job_id = new_job_id()
    t_start = time.time()
    genloop.trace_begin()
    try:
        client = _client()
    except NoLLM as e:
        yield _event("error", message=str(e))
        return

    content: List[Dict[str, Any]] = [{"type": "text", "text": user_message_v2(prompt or "Reconstruct the part shown in the attached drawing/sketch.")}]
    for img in images or []:
        content.append({"type": "image", "source": {"type": "base64", "media_type": img.get("media_type", "image/png"), "data": img["data"]}})
    if draft:
        content[0]["text"] += DRAFT_NOTE
    if images:
        content[0]["text"] += ("\n\nThe attached image(s) are the primary reference. For an engineering drawing: read every dimension, "
                               "use the view layout to fix orientation (third-angle: TOP above FRONT, RIGHT beside FRONT), and "
                               "scale unlabeled features from the labeled ones.")
    messages: List[Dict[str, Any]] = [{"role": "user", "content": content}]

    yield _event("stage", stage="planning", message="Writing the design spec and parametric build123d code...", job_id=job_id)
    deltas: asyncio.Queue = asyncio.Queue()
    with llm_call("generate", on_text=deltas.put_nowait):
        first_turn = asyncio.create_task(_ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages))
    try:
        seen, fenced = await genloop.stream_until(first_turn, deltas, "")
        if fenced:              # the spec is written, the code is coming: show the spec now (the final one replaces it)
            early = extract_spec_text(seen)
            yield _event("spec", spec=early, assumptions=extract_assumptions(early), partial=True)
        text = await first_turn
    finally:
        if not first_turn.done():
            first_turn.cancel()
    spec_text = extract_spec_text(text)
    code = extract_code(text)
    assumptions = extract_assumptions(spec_text)
    yield _event("spec", spec=spec_text, assumptions=assumptions)

    history: List[Dict[str, Any]] = []
    res: Dict[str, Any] = {}
    renders: Dict[str, str] = {}
    build_repairs = check_repairs = 0
    critique_on = (VISION_CRITIQUE if critique is None else critique) and not draft
    critiqued = 0
    title = (prompt or "")[:60]
    pending: List[asyncio.Task] = []

    def repair_call(feedback: str, purpose: str) -> asyncio.Task:
        """Start the repair turn now (it only needs the feedback and the code), as a task: the caller draws the
        renders for the preview while the model is writing."""
        ask_ = REPAIR_PROMPT_V2.format(feedback=feedback, code=code)
        if REPAIR_BLOCKS and code:
            ask_ += "\n\n" + genloop.EDIT_BLOCKS_FORMAT
        messages.extend([{"role": "assistant", "content": text}, {"role": "user", "content": ask_}])
        with llm_call(purpose):
            t = asyncio.create_task(_ask(client, BUILD123D_SYSTEM_PROMPT_V2, list(messages)))
        pending.append(t)
        return t

    try:
        while True:
            turn: Optional[asyncio.Task] = None
            if not code:
                build_repairs += 1                     # counts as a failed build: a model that never writes code ends
                if build_repairs > MAX_BUILD_REPAIRS:
                    yield _event("error", message="The model did not return a program.", job_id=job_id)
                    return
                turn = repair_call("You did not return a ```python code block. Return the complete program.", "repair:no_code")
            else:
                yield _event("stage", stage="building", message="Building B-Rep geometry...")
                async for kind, x in build_job_events(job_id, code):
                    if kind == "geometry":              # the shape, while the checks run
                        yield _event("geometry", job_id=job_id, **x)
                    else:
                        res = x
                renders = {}
                problems = check_feedback(res) if res.get("ok") else []
                history.append({"ok": bool(res.get("ok")), "error": res.get("error"), "checks": problems})
                if not res.get("ok"):
                    build_repairs += 1
                    if build_repairs > MAX_BUILD_REPAIRS:
                        yield _event("error", message=f"Could not build a valid model: {res.get('error')}", code=code, job_id=job_id)
                        return
                    turn = repair_call(f"BUILD FAILED\n{res.get('error')}\n{(res.get('traceback') or '')[-2500:]}", "repair:build")
                elif problems and check_repairs < MAX_CHECK_REPAIRS:
                    check_repairs += 1
                    measured = (res.get("spec_report") or {}).get("measured", {})
                    fb = ("The model built, but measuring it found problems:\n- " + "\n- ".join(problems)
                          + f"\n\nMeasured: {json.dumps(measured)}")
                    if GROUPED_REVIEW and critique_on and critiqued < MAX_CRITIQUE_ROUNDS:
                        critiqued += 1
                        renders = await render_job(job_id, res, title)
                        review = asyncio.create_task(_critique(client, prompt, job_dir(job_id), images, res=dict(res)))
                        pending.append(review)
                        await printability_job(job_id, res)
                        yield _event("preview", **_result_payload(job_id, code, res, renders))
                        yield _event("stage", stage="reviewing", message="Reviewing renders and drawing against the request...")
                        ok, issues = await review
                        if issues and not ok:
                            fb += "\n\nA design review of the rendered model also found:\n- " + "\n- ".join(issues)
                        yield _event("stage", stage="repairing", message=f"Fixing: {problems[0][:120]}")
                        turn = repair_call(fb, "repair:checks+review")
                        text = await turn
                        new_code, text = await resolve_reply(client, messages, text, code, "repair")
                        if new_code:
                            code = new_code
                        continue
                    turn = repair_call(fb, "repair:checks")
                    renders = await render_job(job_id, res, title)        # drawn while the model writes the fix
                    await printability_job(job_id, res)
                    yield _event("preview", **_result_payload(job_id, code, res, renders))
                    yield _event("stage", stage="repairing", message=f"Fixing: {problems[0][:120]}")
                else:
                    renders = await render_job(job_id, res, title)
                    if critique_on and critiqued < MAX_CRITIQUE_ROUNDS:
                        critiqued += 1
                        review = asyncio.create_task(_critique(client, prompt, job_dir(job_id), images, res=dict(res)))
                        pending.append(review)
                        await printability_job(job_id, res)             # alongside the review
                        yield _event("preview", **_result_payload(job_id, code, res, renders))
                        yield _event("stage", stage="reviewing", message="Reviewing renders and drawing against the request...")
                        ok, issues = await review
                        if ok or not issues:
                            break
                        yield _event("stage", stage="repairing", message=f"Review: {issues[0][:120]}")
                        turn = repair_call("A design review of the rendered model found:\n- " + "\n- ".join(issues), "repair:review")
                    else:
                        await printability_job(job_id, res)
                        break
            text = await turn
            new_code, text = await resolve_reply(client, messages, text, code, "repair")
            if new_code:
                code = new_code
    finally:
        for t in pending:
            if not t.done():
                t.cancel()

    payload = _result_payload(job_id, code, res, renders, prompt=prompt, spec=spec_text, assumptions=assumptions,
                              iterations=history, checks=check_feedback(res), elapsed_s=round(time.time() - t_start, 1),
                              draft=draft)
    payload["versions"] = _snapshot(job_id, {}, code, "draft" if draft else "generated")
    payload["timings"] = _timings()
    (job_dir(job_id) / "result.json").write_text(json.dumps(payload, indent=1))
    yield _event("result", **payload)


def _timings() -> Dict[str, Any]:
    tr = genloop.current_trace()
    return {**genloop.summarize(tr), "events": (tr or {}).get("events", [])[-200:]}


def _snapshot(job_id: str, prev: Dict[str, Any], code: str, label: Optional[str]) -> List[Dict[str, Any]]:
    """Append the new code as a version (versions/v<n>.py) and return the version list."""
    vdir = job_dir(job_id) / "versions"
    vdir.mkdir(exist_ok=True)
    versions = list(prev.get("versions") or [])
    if versions and (vdir / f"v{versions[-1]['n']}.py").exists() and (vdir / f"v{versions[-1]['n']}.py").read_text() == code:
        return versions
    n = (versions[-1]["n"] + 1) if versions else 1
    (vdir / f"v{n}.py").write_text(code)
    versions.append({"n": n, "label": label or ("initial" if n == 1 else "change"), "time": time.strftime("%H:%M:%S")})
    return versions[-30:]


def version_code(job_id: str, n: int) -> str:
    p = job_dir(job_id) / "versions" / f"v{int(n)}.py"
    if not p.exists():
        raise FileNotFoundError(f"version {n}")
    return p.read_text()


async def rebuild(job_id: str, code: str, **meta) -> Dict[str, Any]:
    """Build given code in a job dir; keeps the job's earlier prompt/spec metadata."""
    prev: Dict[str, Any] = {}
    rp = job_dir(job_id) / "result.json"
    if rp.exists():
        try:
            prev = json.loads(rp.read_text())
        except Exception:
            prev = {}
    res, renders = await build_and_render(job_id, code)
    if not res.get("ok"):
        if prev:
            rp.write_text(json.dumps(prev, indent=1))  # build_and_render cleared the dir; keep metadata
        return {"ok": False, "job_id": job_id, "error": res.get("error"), "traceback": (res.get("traceback") or "")[-3000:]}
    return _finalize_job(job_id, prev, code, res, renders, **meta)


def _finalize_job(job_id: str, prev: Dict[str, Any], code: str, res: Dict[str, Any], renders: Dict[str, str],
                  **meta) -> Dict[str, Any]:
    """The built job's result.json (keeping the earlier prompt / spec metadata) with the new version appended."""
    keep = {k: prev[k] for k in ("prompt", "spec", "assumptions", "title", "tier", "edits") if k in prev}
    versions = _snapshot(job_id, prev, code, meta.get("label"))
    payload = {"ok": True, **_result_payload(job_id, code, res, renders, checks=check_feedback(res),
                                             **{**keep, **{k: v for k, v in meta.items() if k != "label"}}), "versions": versions}
    (job_dir(job_id) / "result.json").write_text(json.dumps(payload, indent=1))
    return payload


def fork_if_example(job_id: str) -> str:
    """Example jobs (ex-*) are shared; the first change forks them into a fresh job."""
    if not job_id.startswith("ex-"):
        return job_id
    import shutil
    new_id = new_job_id()
    src, dst = job_dir(job_id), job_dir(new_id)
    for f in src.iterdir():
        if f.is_file():
            shutil.copy2(f, dst / f.name)
        elif f.is_dir() and f.name == "versions":
            shutil.copytree(f, dst / "versions", dirs_exist_ok=True)
    rp = dst / "result.json"
    if rp.exists():
        data = json.loads(rp.read_text())
        data["forked_from"] = job_id
        data["job_id"] = new_id
        rp.write_text(json.dumps(data, indent=1))
    return new_id


def load_code(job_id: str) -> str:
    p = job_dir(job_id) / "model.py"
    if not p.exists():
        raise FileNotFoundError(job_id)
    return p.read_text()


# ---------------------------------------------------------------------------
# Interpretations mode
# ---------------------------------------------------------------------------

_INTERP = re.compile(r"^#{2,4}\s*Interpretation\s*(\d+)\s*[:\-]\s*(.*)$", re.M | re.I)


def split_interpretations(text: str) -> List[Dict[str, str]]:
    """Split a multi-interpretation reply into [{title, spec, code}]."""
    marks = list(_INTERP.finditer(text or ""))
    if not marks:
        code = extract_code(text)
        return [{"title": "Interpretation 1", "spec": extract_spec_text(text), "code": code}] if code else []
    out = []
    for i, m in enumerate(marks):
        chunk = text[m.end(): marks[i + 1].start() if i + 1 < len(marks) else len(text)]
        code = extract_code(chunk)
        if code:
            out.append({"title": m.group(2).strip() or f"Interpretation {m.group(1)}",
                        "spec": extract_spec_text(chunk), "code": code})
    return out


async def _parallel_interpretations(client, prompt: str, images: Optional[List[Dict[str, str]]], n: int
                                    ) -> List[Dict[str, str]]:
    """STUDIO_PARALLEL_VARIANTS: plan the readings in one short turn (same system prompt, so it also writes the
    cache the parallel turns read), then generate each reading in its own turn concurrently. [] on any failure
    (the caller falls back to the single-turn path)."""
    from .ai_prompts_v2 import VARIANTS_PLAN_INSTRUCTION, VARIANT_IMPLEMENT_INSTRUCTION
    imgs = [{"type": "image", "source": {"type": "base64", "media_type": i.get("media_type", "image/png"), "data": i["data"]}}
            for i in images or []]
    plan_msg = [{"role": "user", "content": [{"type": "text", "text": user_message_v2(prompt) + "\n"
                                              + VARIANTS_PLAN_INSTRUCTION.format(n=n)}] + imgs}]
    try:
        with llm_call("variants:plan", cache_tail=False):
            text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, plan_msg, max_tokens=4000)
        m = re.search(r"\{.*\}", text, re.S)
        plan = [it for it in (json.loads(m.group(0)).get("interpretations") or []) if isinstance(it, dict)][:n] if m else []
    except Exception as e:
        print(f"[studio] variants plan failed, single turn instead: {e}")
        return []
    if not plan:
        return []

    async def one(it: Dict[str, Any]) -> Optional[Dict[str, str]]:
        title = str(it.get("title") or "Interpretation").strip()[:200]
        msg = [{"role": "user", "content": [{"type": "text", "text": user_message_v2(prompt) + "\n" + VARIANT_IMPLEMENT_INSTRUCTION
                                             .format(title=title, reading=str(it.get("reading") or "")[:1500])}] + imgs}]
        with llm_call("variants:one", cache_tail=False):
            t = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, msg)
        code = extract_code(t)
        return {"title": title, "spec": extract_spec_text(t), "code": code} if code else None
    got = await asyncio.gather(*(one(it) for it in plan), return_exceptions=True)
    return [g for g in got if isinstance(g, dict)]


async def variants_stream(prompt: str, images: Optional[List[Dict[str, str]]] = None, n: int = 3) -> AsyncGenerator[str, None]:
    """Generate up to n distinct interpretations, build each (with one measured-check repair), return them all."""
    base_id = new_job_id()
    genloop.trace_begin()
    try:
        client = _client()
    except NoLLM as e:
        yield _event("error", message=str(e))
        return
    content: List[Dict[str, Any]] = [{"type": "text", "text": user_message_v2(prompt) + "\n" + VARIANTS_INSTRUCTION.format(n=n)}]
    for img in images or []:
        content.append({"type": "image", "source": {"type": "base64", "media_type": img.get("media_type", "image/png"), "data": img["data"]}})
    yield _event("stage", stage="planning", message=f"Working out up to {n} readings of the request...")
    interps = await _parallel_interpretations(client, prompt, images, n) if PARALLEL_VARIANTS else []
    if not interps:
        with llm_call("variants"):
            text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, [{"role": "user", "content": content}], max_tokens=24000)
        interps = split_interpretations(text)[:n]
    if not interps:
        yield _event("error", message="The model did not return any program.")
        return
    yield _event("stage", stage="building", message=f"Building {len(interps)} interpretation(s)...")

    async def build_one(k: int, it: Dict[str, str]) -> Optional[Dict[str, Any]]:
        job_id = f"{base_id}-v{k + 1}"
        code = it["code"]
        res = await build_job(job_id, code)                    # renders once, for the variant that is kept
        problems = [] if not res.get("ok") else check_feedback(res)
        if not res.get("ok") or problems:
            backup = _backup(job_id) if res.get("ok") else None
            feedback = (f"BUILD FAILED\n{res.get('error')}\n{(res.get('traceback') or '')[-2000:]}" if not res.get("ok")
                        else "The model built, but measuring it found problems:\n- " + "\n- ".join(problems))
            with llm_call("variants:repair"):
                fix = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, [
                    {"role": "user", "content": user_message_v2(prompt) + f"\n\nImplement this interpretation: {it['title']}"},
                    {"role": "assistant", "content": f"{it['spec']}\n```python\n{code}\n```"},
                    {"role": "user", "content": REPAIR_PROMPT_V2.format(feedback=feedback, code=code)}])
            new_code = extract_code(fix)
            if new_code:
                res2 = await build_job(job_id, new_code)
                if res2.get("ok"):
                    code, res = new_code, res2
                elif backup is not None:                        # the repair broke it: the first build's files back
                    _restore(job_id, backup)
        if not res.get("ok"):
            return None
        renders = await render_job(job_id, res, it["title"][:60])
        await printability_job(job_id, res)
        payload = _result_payload(job_id, code, res, renders, prompt=prompt, spec=it["spec"], title=it["title"],
                                  assumptions=extract_assumptions(it["spec"]), checks=check_feedback(res))
        (job_dir(job_id) / "result.json").write_text(json.dumps(payload, indent=1))
        return payload

    results = await asyncio.gather(*(build_one(k, it) for k, it in enumerate(interps)))
    ok = [r for r in results if r]
    if not ok:
        yield _event("error", message="None of the interpretations built.")
        return
    if images:
        # rank by how well each variant's silhouette matches the reference picture (best view of 14); on the photo
        # benchmark this pick beats the average candidate by +0.04..0.08
        yield _event("stage", stage="ranking", message="Comparing each variant with your picture...")
        for v in ok:
            try:
                v["photo_match"] = round(await asyncio.to_thread(_photo_match_job, v["job_id"], images[0]), 3)
            except Exception as e:                           # ranking is advisory; never fail the request on it
                print(f"[studio] photo match skipped: {e}")
        ok.sort(key=lambda v: -v.get("photo_match", 0.0))
    yield _event("variants", variants=ok)


def _photo_match_job(job_id: str, image: Dict[str, str]) -> float:
    from .photo_match import photo_match
    from .printability import load_glb_part
    from .render_mesh import load_mesh
    out = job_dir(job_id)
    res = json.loads((out / "result.json").read_text())
    glbs = [(p["name"], out / str(p["glb"]).rsplit("/", 1)[-1]) for p in (res.get("parts") or []) if isinstance(p, dict) and p.get("glb")]
    glbs = [(n, g) for n, g in glbs if g.exists()]
    parts = [(n, load_glb_part(str(g))) for n, g in glbs] if len(glbs) > 1 else [("model", load_mesh(str(out / "model.stl")))]
    return photo_match(image, parts)[0]                      # silhouettes only: colours do not matter


# ---------------------------------------------------------------------------
# Conversational edits
# ---------------------------------------------------------------------------

def _safe_part(part: str) -> str:
    return re.sub(r"[^A-Za-z0-9_-]", "_", part)[:60] or "part"


def assembly_animation(job_id: str) -> Dict[str, Any]:
    """Step-by-step assembly animation (GIF) of a multi-part job, from its build order (ASSEMBLY; bench
    sub-assemblies are put together beside the model and fitted as one unit). Built from the exported per-part STEP
    files, so the generated program is never run in this process; cached until the next rebuild."""
    out = job_dir(job_id)
    rp = out / "result.json"
    res = json.loads(rp.read_text()) if rp.exists() else {}
    plist = [p for p in (res.get("parts") or []) if isinstance(p, dict) and p.get("step")]
    if len(plist) < 2:
        raise FileNotFoundError("not an assembly")
    gif = out / "assembly.gif"
    newest = max((out / str(p["step"]).rsplit("/", 1)[-1]).stat().st_mtime for p in plist)
    if not gif.exists() or gif.stat().st_mtime < newest:
        import build123d as bd
        from .assembly_anim import assembly_animation as animate
        parts = [(p["name"], bd.import_step(str(out / str(p["step"]).rsplit("/", 1)[-1]))) for p in plist]
        order = res.get("assembly_order") or [p["name"] for p in plist]
        animate(parts, order, res.get("purchased") or [], str(gif), size=640, colors=res.get("colors"))
    return {"gif": artifact_url(job_id, gif.name), "ordered": bool(res.get("assembly_order"))}


def motion_animation(job_id: str) -> Dict[str, Any]:
    """The job's MOTION parameters animated (GIF): the program is re-run at every frame, so linkages follow their real
    kinematics. That runs the generated code, so it happens in the sandboxed runner subprocess, never here. Cached
    until the next rebuild."""
    import subprocess
    out = job_dir(job_id)
    code_p = out / "model.py"
    rp = out / "result.json"
    res = json.loads(rp.read_text()) if rp.exists() else {}
    if not code_p.exists() or not res.get("motion"):
        raise FileNotFoundError("no MOTION in this model")
    gif = out / "motion.gif"
    if not gif.exists() or gif.stat().st_mtime < code_p.stat().st_mtime:
        job = {"mode": "motion_anim", "code": code_p.read_text(), "out": str(gif), "frames": 30, "size": 560,
               "cpu_seconds": 240, "mem_bytes": 4 * 1024 ** 3}
        p = subprocess.run([sys.executable, str(RUNNER)], input=json.dumps(job).encode(), cwd=str(BACKEND_DIR),
                           capture_output=True, timeout=300, env={**os.environ, "PROMETHEUS_OCC_SANDBOX": "1"})
        text = p.stdout.decode(errors="replace")
        i = text.rfind(RUNNER_RESULT_MARKER)
        r = json.loads(text[i + len(RUNNER_RESULT_MARKER):]) if i >= 0 else {"ok": False}
        if not r.get("ok") or not gif.exists():
            raise ValueError(r.get("error") or "motion animation failed")
    params = list(dict.fromkeys(m.get("param") for m in res.get("motion") or [] if isinstance(m, dict)))
    return {"gif": artifact_url(job_id, gif.name), "params": params}


def part_drawing(job_id: str, part: str) -> Dict[str, Any]:
    """Dimensioned engineering drawing of one part of a job, from its exact B-rep (see part_drawing.py): rendered on
    first request and cached until the next rebuild. ``part`` is a name from the job's parts, or "model" for the whole
    single-part model. Returns the drawing URLs and the part frame (drawing axes and datum in model coordinates)."""
    out = job_dir(job_id)
    rp = out / "result.json"
    res = json.loads(rp.read_text()) if rp.exists() else {}
    parts = {p["name"]: p for p in (res.get("parts") or []) if isinstance(p, dict)}
    if part in parts and parts[part].get("step"):
        step = out / str(parts[part]["step"]).rsplit("/", 1)[-1]
    elif part == "model" or not parts:
        step = out / "model.step"
    else:
        raise FileNotFoundError(part)
    if not step.exists():
        raise FileNotFoundError(part)
    stem = out / f"dwg_{_safe_part(part)}"
    png, meta = stem.with_suffix(".png"), stem.with_suffix(".json")
    if not (png.exists() and meta.exists()) or png.stat().st_mtime < step.stat().st_mtime:
        import build123d as bd
        from .part_drawing import part_drawing as draw
        mat = (parts.get(part) or {}).get("material")
        info = draw(bd.import_step(str(step)), part, stem, date=time.strftime("%Y-%m-%d"),
                    part_no=f"{job_id[:8]}-{_safe_part(part)}"[:30], **({"material": mat} if mat else {}))
        meta.write_text(json.dumps(info))
    info = json.loads(meta.read_text())
    return {"part": part, "drawing": artifact_url(job_id, png.name), "pdf": artifact_url(job_id, stem.name + ".pdf"),
            "size": info.get("size"), "scale": info.get("scale"), "frame": info.get("frame"),
            "holes": info.get("holes"), "radii": info.get("radii"), "form": info.get("form")}


def mark_drawing(job_id: str, pins: List[Dict[str, Any]], part: Optional[str] = None) -> Optional[Path]:
    """Stamp numbered reviewer pins (x, y as fractions of the image) on the job's drawing (or on one part's drawing);
    returns the marked image."""
    from PIL import Image, ImageDraw
    from .render_mesh import _font
    src = job_dir(job_id) / (f"dwg_{_safe_part(part)}.png" if part else "drawing.png")
    if not src.exists() or not pins:
        return None
    im = Image.open(src).convert("RGB")
    d = ImageDraw.Draw(im)
    r = max(12, im.width // 90)
    f = _font(int(r * 1.3))
    for k, p in enumerate(pins, 1):
        x, y = float(p["x"]) * im.width, float(p["y"]) * im.height
        d.ellipse((x - r, y - r, x + r, y + r), outline=(200, 30, 30), width=3, fill=(255, 235, 235))
        d.text((x - r * 0.45, y - r * 0.75), str(k), fill=(200, 30, 30), font=f)
    rev = job_dir(job_id) / "reviews"                  # a subfolder survives rebuilds: the history of review rounds
    rev.mkdir(exist_ok=True)
    out = rev / f"review_{len(list(rev.glob('review_*.png'))) + 1}.png"
    im.save(out)
    return out


def pins_instruction(instruction: str, pins: List[Dict[str, Any]], part: Optional[str] = None,
                     frame: Optional[Dict[str, Any]] = None) -> str:
    lines = [instruction.strip()] if instruction.strip() else []
    if part:
        lines.append(f"These comments are about ONE part, {part!r}: the attached sheet is its dimensioned engineering "
                     "drawing. Change only the code that shapes this part. Keep its interfaces with the other parts (mating "
                     "holes, bosses, the faces it bolts to) where they are unless a comment asks otherwise, and keep the "
                     "rest of the assembly unchanged.")
        if frame:
            lines.append(f"Drawing coordinates are measured from the datum (0,0,0) = model point {tuple(frame['datum'])}; "
                         f"drawing X = model direction {tuple(frame['X'])}, Y = {tuple(frame['Y'])}, "
                         f"Z = {tuple(frame['Z'])}.")
    lines.append("Reviewer comments, pinned on the attached drawing (red numbered circles; each points at the view and "
                 "feature it is about). Apply every one; keep everything else as it is:")
    lines += [f"{k}. {str(p.get('text', '')).strip()}" for k, p in enumerate(pins, 1)]
    return "\n".join(lines)


async def edit_stream(job_id: str, instruction: str, pins: Optional[List[Dict[str, Any]]] = None,
                      part: Optional[str] = None, images: Optional[List[Path]] = None) -> AsyncGenerator[str, None]:
    """Apply a natural-language edit to an existing job's program, rebuild, and repair from measurements. ``pins``
    (drawing-first review): comments pinned on the drawing; the marked drawing is sent to the model with them. With
    ``part``, the pins are on that part's own dimensioned drawing and the edit is scoped to that part."""
    genloop.trace_begin()
    try:
        client = _client()
    except NoLLM as e:
        yield _event("error", message=str(e))
        return
    prev: Dict[str, Any] = {}
    rp = job_dir(job_id) / "result.json"
    if rp.exists():
        prev = json.loads(rp.read_text())
    code = load_code(job_id)
    measured = json.dumps({k: prev.get("measure", {}).get(k) for k in ("size", "volume", "solids")})
    frame = None
    if part:
        try:
            frame = (await asyncio.to_thread(part_drawing, job_id, part)).get("frame")
        except (FileNotFoundError, ValueError):
            yield _event("error", message=f"No part named {part!r} in this model.")
            return
    marked = mark_drawing(job_id, pins, part) if pins else None
    if pins:
        instruction = pins_instruction(instruction, pins, part, frame)
    elif part:
        instruction = f"Change only the part {part!r} (keep its interfaces with the other parts): {instruction}"
    hints = part_code_hints(code, [part]) if part else []
    if hints:                                           # straight to the lines that shape it
        instruction += "\n\nWhere that part is in the program:\n- " + "\n- ".join(hints)
    yield _event("stage", stage="editing", message=f"Applying: {instruction[:120]}" if not pins else f"Applying {len(pins)} pinned comment(s)...")
    edit_text = EDIT_PROMPT_V2.format(prompt=prev.get("prompt", ""), instruction=instruction, measured=measured, code=code)
    if EDIT_BLOCKS:
        edit_text += "\n\n" + genloop.EDIT_BLOCKS_FORMAT
    content: Any = edit_text
    attach = ([marked] if marked is not None else []) + [Path(i) for i in (images or []) if Path(i).exists()]
    if attach:
        content = [{"type": "text", "text": edit_text}] + [
            {"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _png_b64(a)}} for a in attach]
    messages: List[Dict[str, Any]] = [{"role": "user", "content": content}]
    with llm_call("edit"):
        text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages)
    summary = genloop.summary_line(text)
    new_code, text = await resolve_reply(client, messages, text, code, "edit")
    new_code = new_code or code
    # build only inside the loop (a geometry preview after each build); render once, at the end; a failed edit
    # restores the job's files instead of rebuilding the old model
    backup = _backup(job_id)
    res: Dict[str, Any] = {}
    guarded = False
    good: Optional[Tuple[str, Dict[str, Any], Path]] = None
    finished = False
    try:
        for attempt in range(MAX_BUILD_REPAIRS + 1):
            yield _event("stage", stage="building", message="Rebuilding...")
            async for kind, x in build_job_events(job_id, new_code):
                if kind == "geometry":                  # the new shape, before the checks finish
                    yield _event("geometry", job_id=job_id, **x)
                else:
                    res = x
            checks = check_feedback(res) if res.get("ok") else []
            if EDIT_REPAIR == "introduced":
                checks = new_findings(prev.get("checks") or [], checks)
            if res.get("ok"):
                yield _event("preview", **_result_payload(job_id, new_code, res, {}))
            if res.get("ok") and not checks:
                before_sig = prev.get("part_signatures") or {}
                outside = ({n: how for n, how in changed_parts(before_sig, part_signatures(res)).items() if n != part}
                           if part and len(before_sig) > 1 and not guarded else {})
                if not outside or attempt >= MAX_BUILD_REPAIRS:
                    break
                guarded = True                              # once: a one-part edit changed other parts
                yield _event("stage", stage="repairing",
                             message=f"Checking changes outside {part!r}: {', '.join(list(outside)[:4])}")
                messages += [{"role": "assistant", "content": text},
                             {"role": "user", "content": _scope_message(outside) + ("\n\n" + genloop.EDIT_BLOCKS_FORMAT
                                                                                     if EDIT_BLOCKS else "")}]
                good = (new_code, res, _backup(job_id, ".good"))   # a clean build: kept if the scope fix breaks it
                with llm_call("edit:scope"):
                    text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages)
                fixed, text = await resolve_reply(client, messages, text, new_code, "edit:scope")
                if not fixed or fixed == new_code:          # the model says the changes are needed: keep the build
                    break
                new_code = fixed
                continue
            if attempt >= MAX_BUILD_REPAIRS:
                break
            feedback = (f"BUILD FAILED\n{res.get('error')}\n{res.get('traceback') or ''}" if not res.get("ok")
                        else "The edited model built, but measuring it found problems:\n- " + "\n- ".join(checks))
            yield _event("stage", stage="repairing", message=feedback.splitlines()[0][:120])
            fix = REPAIR_PROMPT_V2.format(feedback=feedback, code=new_code)
            if EDIT_BLOCKS:
                fix += "\n\n" + genloop.EDIT_BLOCKS_FORMAT
            messages += [{"role": "assistant", "content": text}, {"role": "user", "content": fix}]
            with llm_call("edit:repair"):
                text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages)
            fixed, text = await resolve_reply(client, messages, text, new_code, "edit:repair")
            new_code = fixed or new_code
        if not res.get("ok") and good is not None:          # the scope fix broke it: the clean build before it
            new_code, res, gdir = good
            _restore(job_id, gdir)
        if not res.get("ok"):
            _restore(job_id, backup)                                          # the last good model, as it was
            finished = True
            yield _event("error", message=f"The edit didn't build ({res.get('error')}). Kept the previous model.")
            return
        renders = await render_job(job_id, res)
        await printability_job(job_id, res)
        history = prev.get("edits", []) + [{"instruction": instruction, "summary": summary, **({"pins": pins} if pins else {}),
                                            **({"part": part} if part else {})}]
        res = _finalize_job(job_id, prev, new_code, res, renders, label=f"edit: {instruction[:60]}", edits=history)
        res["timings"] = _timings()
        finished = True
        yield _event("result", **res, edit_summary=summary)
    finally:
        if not finished:                                # an error or a disconnect mid-edit: the previous files back
            restore_job_files(job_id, backup)


# ---------------------------------------------------------------------------
# The fast targeted edit: "circle and suggest" (the viewer's annotation bundle)
# ---------------------------------------------------------------------------
#
# edit_from_annotation(code, bundle)  -> the edited program, from one model turn: the program (its own cached block),
#     the annotation in words + where its parts are built in the code + the marked screenshot; the reply is
#     SEARCH/REPLACE blocks, so the turn writes only the changed lines. No job dir needed: the viewer (or anything
#     with a program file) builds the result itself.
# continue_edit(state, feedback)      -> the next program after a failed build / new check findings, same conversation.
# annotate_stream(job_id, bundle)     -> the Studio-job version (SSE): edit, build, a "preview" event as soon as the
#     geometry exists (before the renders and the print report), repair only findings the edit INTRODUCED, renders,
#     result. A failed edit restores the previous files without rebuilding them.

def _norm_finding(p: str) -> str:
    """A check finding without its numbers: the same problem before and after an edit compares equal."""
    return re.sub(r"(?<![\w.])-?\d+(?:\.\d+)?(?:e-?\d+)?(?![\w])", "#", p)     # 'link_1', 'M3' keep their digits


def part_signatures(res: Dict[str, Any]) -> Dict[str, Any]:
    """Per part: bounding-box size, face count, mass and centre of gravity: enough to tell whether an edit changed or
    moved a part (an edit's scope guard; small enough to keep in result.json)."""
    mp = (res.get("mass") or {}).get("parts") or {}
    out = {}
    for p in res.get("parts") or []:
        if not isinstance(p, dict) or not p.get("name"):
            continue
        m = mp.get(p["name"]) or {}
        out[p["name"]] = {"bbox": [round(float(v), 2) for v in p.get("bbox") or []], "faces": p.get("face_count"),
                          "g": m.get("g"), "cg": m.get("cg")}
    return out


def changed_parts(before: Dict[str, Any], after: Dict[str, Any], tol_mm: float = 0.05) -> Dict[str, str]:
    """{part: how it changed} between two part_signatures (added / removed / resized / moved / reshaped)."""
    out = {}
    for n in set(before) | set(after):
        a, b = before.get(n), after.get(n)
        if a is None or b is None:
            out[n] = "added" if a is None else "removed"
            continue
        if a.get("bbox") and b.get("bbox") and any(abs(x - y) > tol_mm for x, y in zip(a["bbox"], b["bbox"])):
            out[n] = f"size {' x '.join(f'{v:g}' for v in a['bbox'])} -> {' x '.join(f'{v:g}' for v in b['bbox'])} mm"
        elif a.get("cg") and b.get("cg") and any(abs(x - y) > tol_mm for x, y in zip(a["cg"], b["cg"])):
            out[n] = f"moved (centre of mass {tuple(a['cg'])} -> {tuple(b['cg'])})"
        elif (a.get("faces") != b.get("faces")) or (a.get("g") and b.get("g") and abs(a["g"] - b["g"]) > 0.005 * a["g"]):
            out[n] = "reshaped (same size and place, different faces or volume)"
    return out


def new_findings(before: List[str], after: List[str]) -> List[str]:
    seen = {_norm_finding(p) for p in before or []}
    return [p for p in after or [] if _norm_finding(p) not in seen]


def part_code_hints(code: str, names: List[str]) -> List[str]:
    """Where in the program each named part is shaped: the `parts` entry's expression and the top-level statements
    (line ranges) that assign the names it uses. Cheap (ast only) and lets the model go straight to the right lines."""
    import ast
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return []
    exprs: Dict[str, ast.AST] = {}
    for node in tree.body:
        tgt = node.targets if isinstance(node, ast.Assign) else []
        for t in tgt:
            if isinstance(t, ast.Name) and t.id == "parts" and isinstance(node.value, ast.Dict):
                for k, v in zip(node.value.keys, node.value.values):
                    if isinstance(k, ast.Constant) and isinstance(k.value, str):
                        exprs[k.value] = v
            if isinstance(t, ast.Subscript) and isinstance(t.value, ast.Name) and t.value.id == "parts" \
                    and isinstance(t.slice, ast.Constant) and isinstance(t.slice.value, str):
                exprs[t.slice.value] = node.value
    defs: Dict[str, Tuple[int, int]] = {}
    for node in tree.body:
        span_ = (node.lineno, getattr(node, "end_lineno", node.lineno))
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            defs[node.name] = span_
        for t in (node.targets if isinstance(node, ast.Assign) else [getattr(node, "target", None)]):
            for n in ast.walk(t) if t is not None else []:
                if isinstance(n, ast.Name):
                    defs.setdefault(n.id, span_)
                    if defs[n.id] != span_ and span_[0] > defs[n.id][0]:
                        defs[n.id] = (defs[n.id][0], span_[1])      # assigned again later: cover both
    out = []
    for name in names[:6]:
        e = exprs.get(name)
        if e is None:
            continue
        used = sorted({n.id for n in ast.walk(e) if isinstance(n, ast.Name) and n.id in defs and n.id != "parts"})
        where = ", ".join(f"`{u}` (lines {defs[u][0]}-{defs[u][1]})" for u in used[:5])
        out.append(f"Part {name!r} is `parts[{name!r}] = {ast.get_source_segment(code, e) or '?'}`"
                   + (f", built from {where}." if where else "."))
    return out


def annotation_text(bundle: Dict[str, Any]) -> str:
    """The bundle in words: the viewer's own ``instruction`` when it sent one (studio_view.instruction_text), else
    built here from the text, the marks and the pins."""
    if bundle.get("instruction"):
        return str(bundle["instruction"])[:6000]
    lines = []
    if bundle.get("text"):
        lines.append(f"The suggestion: {bundle['text']}")
    for k, m in enumerate(bundle.get("marks") or [], 1):
        ps = ", ".join(f"'{q.get('name')}'" + (f" ({round(100 * float(q.get('share', 0)))} %)" if q.get("share") else "")
                       for q in (m.get("parts") or [])[:6] if isinstance(q, dict)) or "empty space (no part)"
        at = f" around ({', '.join(f'{float(x):g}' for x in m['center3d'])}) mm" if m.get("center3d") else ""
        lines.append(f"Mark {k}: {m.get('kind', 'circle')} on {ps}{at}" + (f": \"{m['note']}\"" if m.get("note") else "") + ".")
    for k, q in enumerate(bundle.get("pins") or [], 1):
        at = ", ".join(f"{float(x):g}" for x in q.get("point") or []) or "?"
        lines.append(f"Pin {k} on '{q.get('part') or '?'}' at ({at}) mm"
                     + (f", surface normal ({', '.join(f'{float(x):g}' for x in q['normal'])})" if q.get("normal") else "")
                     + (f": \"{q['note']}\"" if q.get("note") else "") + ".")
    if bundle.get("selected"):
        lines.append("Parts selected: " + ", ".join(f"'{x}'" for x in bundle["selected"]) + ".")
    return "\n".join(lines) or "(no suggestion text)"


def _scope_message(outside: Dict[str, str]) -> str:
    return ("The edit built cleanly, but it also changed parts the user did not mark: "
            + "; ".join(f"{n!r}: {how}" for n, how in list(outside.items())[:12])
            + ". Keep every part outside the suggestion exactly as it was, unless the suggestion needs the change (a "
              "mating hole, a part that bolts to the marked one, a shared parameter). If every change is needed, reply "
              "with one line saying why and no code or blocks; otherwise restore those parts.")


def scope_feedback(bundle: Dict[str, Any], before: Dict[str, Any], after: Dict[str, Any]) -> Optional[str]:
    """For a caller that builds the edited program itself (the viewer): ``before`` / ``after`` are build results (or
    part_signatures). Returns the message for continue_edit when parts outside the marked scope changed, else None."""
    sig = lambda r: r if all(isinstance(v, dict) and "bbox" in v for v in r.values()) else part_signatures(r)
    b, a = sig(before or {}), sig(after or {})
    scope = _annotation_scope(bundle)
    if not scope or len(b) < 2:
        return None
    outside = {n: how for n, how in changed_parts(b, a).items() if n not in scope}
    return _scope_message(outside) if outside else None


def _annotation_scope(bundle: Dict[str, Any]) -> set:
    """The part names an annotation is about (marks, pins, selection, the viewer's ranked parts)."""
    names = {q.get("name") for q in bundle.get("parts") or [] if isinstance(q, dict)}
    names |= {q.get("part") for q in bundle.get("pins") or [] if isinstance(q, dict)}
    names |= {str(x) for x in bundle.get("selected") or []}
    for m in bundle.get("marks") or []:
        names |= {q.get("name") for q in m.get("parts") or [] if isinstance(q, dict)}
    return {n for n in names if n}


def _bundle_images(bundle: Dict[str, Any], images: Optional[List[Dict[str, str]]] = None) -> List[Dict[str, Any]]:
    """The marked screenshot as an image block: a data URL / base64 in the bundle, or the viewer's saved file."""
    out = []
    for img in images or []:
        out.append({"type": "image", "source": {"type": "base64", "media_type": img.get("media_type", "image/png"),
                                                "data": img["data"]}})
    v = bundle.get("image_marked") or (bundle.get("images") or {}).get("marked")
    if isinstance(v, str) and v:
        if v.startswith("data:image/") and ";base64," in v:
            mt, data = v[5:].split(";base64,", 1)
            if mt in ("image/png", "image/jpeg", "image/webp", "image/gif"):
                out.append({"type": "image", "source": {"type": "base64", "media_type": mt, "data": data}})
        elif Path(v).is_file():
            out.append({"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": _png_b64(Path(v))}})
    return out[:4]


async def edit_from_annotation(code: str, bundle: Dict[str, Any], prompt: str = "", measured: Any = None,
                               client=None, images: Optional[List[Dict[str, str]]] = None) -> Dict[str, Any]:
    """One model turn turning an annotation bundle into an edited program (see the section comment). Returns
    {"ok", "code", "summary", "mode": "blocks" | "full" | "none", "errors", "state"}; pass ``state`` to
    continue_edit for a repair turn."""
    from .ai_prompts_v2 import ANNOTATE_CODE_PROMPT, ANNOTATE_PROMPT
    client = client or _client()
    names = [q["name"] for q in bundle.get("parts") or [] if isinstance(q, dict) and q.get("name")]
    names += [q.get("part") for q in bundle.get("pins") or [] if isinstance(q, dict) and q.get("part")]
    names += [str(x) for x in bundle.get("selected") or []]
    for m in bundle.get("marks") or []:
        names += [q.get("name") for q in m.get("parts") or [] if isinstance(q, dict) and q.get("name")]
    hints = part_code_hints(code, list(dict.fromkeys(n for n in names if n)))
    annotation = annotation_text(bundle) + ("\n\nWhere the marked parts are in the program:\n- " + "\n- ".join(hints)
                                            if hints else "")
    ask_ = ANNOTATE_PROMPT.format(prompt=prompt or "(see the program)", annotation=annotation,
                                  measured=json.dumps(measured) if measured is not None else "(not given)")
    content = ([{"type": "text", "text": ANNOTATE_CODE_PROMPT.format(code=code), "cache_control": {"type": "ephemeral"}}]
               + _bundle_images(bundle, images)
               + [{"type": "text", "text": ask_ + "\n\n" + genloop.EDIT_BLOCKS_FORMAT}])
    messages: List[Dict[str, Any]] = [{"role": "user", "content": content}]
    with llm_call("annotate"):
        text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages)
    mode = "blocks" if genloop.has_edit_blocks(text) else ("full" if extract_code(text) else "none")
    new_code, text2 = await resolve_reply(client, messages, text, code, "annotate")
    if text2 is not text:
        mode = "full" if new_code else "none"
    state = {"messages": messages + [{"role": "assistant", "content": text2}], "code": new_code or code}
    return {"ok": bool(new_code), "code": new_code or code, "summary": genloop.summary_line(text), "mode": mode,
            "errors": [] if new_code else ["the model returned no usable change"], "state": state}


async def continue_edit(state: Dict[str, Any], feedback: str, client=None) -> Dict[str, Any]:
    """A repair turn in the same edit conversation (the build failed, or the edit introduced check findings)."""
    client = client or _client()
    code = state["code"]
    messages = list(state["messages"]) + [{"role": "user", "content": REPAIR_PROMPT_V2.format(feedback=feedback, code=code)
                                           + "\n\n" + genloop.EDIT_BLOCKS_FORMAT}]
    with llm_call("annotate:repair"):
        text = await _ask(client, BUILD123D_SYSTEM_PROMPT_V2, messages)
    new_code, text2 = await resolve_reply(client, messages, text, code, "annotate:repair")
    state = {"messages": messages + [{"role": "assistant", "content": text2}], "code": new_code or code}
    return {"ok": bool(new_code), "code": new_code or code, "summary": genloop.summary_line(text), "state": state}


async def prewarm_annotation(code: str, client=None) -> Dict[str, Any]:
    """Write the system prompt + this program to the prompt cache (a max_tokens=0 request: prefill only, no output
    billed), so a suggestion on this version starts with both read from the cache. Call it when the viewer shows a
    new version; worth it only when a suggestion is likely within the cache lifetime (5 min). Returns the usage."""
    from .ai_prompts_v2 import ANNOTATE_CODE_PROMPT
    client = client or _client()
    kw = genloop.request_kwargs(_model(), BUILD123D_SYSTEM_PROMPT_V2, [{"role": "user", "content": [
        {"type": "text", "text": ANNOTATE_CODE_PROMPT.format(code=code), "cache_control": {"type": "ephemeral"}},
        {"type": "text", "text": "(the suggestion follows)"}]}], 0, cache_tail=False)
    if genloop._fast_for("annotate", kw["model"]):        # speeds do not share cached prefixes: warm the one used
        kw["extra_body"] = {**(kw.get("extra_body") or {}), "speed": "fast"}
    t0 = time.time()
    msg = await client.messages.create(**kw)
    u = getattr(msg, "usage", None)
    return {"s": round(time.time() - t0, 2), "cache_creation_input_tokens": getattr(u, "cache_creation_input_tokens", None),
            "cache_read_input_tokens": getattr(u, "cache_read_input_tokens", None)}


def edit_from_annotation_sync(code: str, bundle: Dict[str, Any], **kw) -> Dict[str, Any]:
    """edit_from_annotation for threaded callers (the viewer's http.server): runs its own event loop."""
    return asyncio.run(edit_from_annotation(code, bundle, **kw))


def _backup(job_id: str, name: str = ".before_edit") -> Path:
    import shutil
    d = job_dir(job_id)
    b = d / "versions" / name
    if b.exists():
        shutil.rmtree(b)
    b.mkdir(parents=True)
    for f in d.iterdir():
        if f.is_file():
            shutil.copy2(f, b / f.name)
    return b


def _restore(job_id: str, b: Path) -> None:
    import shutil
    d = job_dir(job_id)
    for f in d.iterdir():
        if f.is_file():
            f.unlink()
    for f in b.iterdir():
        shutil.copy2(f, d / f.name)


async def annotate_stream(job_id: str, bundle: Dict[str, Any], images: Optional[List[Dict[str, str]]] = None
                          ) -> AsyncGenerator[str, None]:
    """SSE: apply a viewer annotation bundle to a Studio job (see the section comment). Events: stage, preview
    (geometry built: GLB/STEP urls, measure, before the checks finish and the renders exist), result | error."""
    genloop.trace_begin()
    try:
        client = _client()
    except NoLLM as e:
        yield _event("error", message=str(e))
        return
    rp = job_dir(job_id) / "result.json"
    prev: Dict[str, Any] = json.loads(rp.read_text()) if rp.exists() else {}
    code0 = load_code(job_id)
    measured = {k: prev.get("measure", {}).get(k) for k in ("size", "volume", "solids")}
    yield _event("stage", stage="editing", message=f"Applying: {(bundle.get('text') or 'the marked change')[:120]}")
    r = await edit_from_annotation(code0, bundle, prompt=prev.get("prompt", ""), measured=measured, client=client,
                                   images=images)
    if not r["ok"]:
        yield _event("error", message="The model returned no usable change. Kept the previous model.")
        return
    backup = _backup(job_id)
    code, res = r["code"], {}
    summary, mode = r["summary"], r.get("mode")             # the edit's own; repair turns keep them
    scope = _annotation_scope(bundle)
    before_sig = prev.get("part_signatures") or {}
    guarded, outside = False, {}
    good: Optional[Tuple[str, Dict[str, Any], Path]] = None
    finished = False
    try:
        for attempt in range(MAX_BUILD_REPAIRS + 1):
            yield _event("stage", stage="building", message="Rebuilding...")
            async for kind, x in build_job_events(job_id, code):
                if kind == "geometry":                  # the new shape, before the checks finish
                    yield _event("geometry", job_id=job_id, **x)
                else:
                    res = x
            if res.get("ok"):
                yield _event("preview", **_result_payload(job_id, code, res, {}))
            problems = check_feedback(res) if res.get("ok") else []
            introduced = new_findings(prev.get("checks") or [], problems)
            if res.get("ok") and not introduced:
                changed = changed_parts(before_sig, part_signatures(res)) if before_sig and len(before_sig) > 1 else {}
                outside = {n: how for n, how in changed.items() if n not in scope} if scope else {}
                if not outside or guarded or attempt >= MAX_BUILD_REPAIRS:
                    break
                guarded = True                     # once: parts the user did not mark changed (BenchCAD: edits often
                good = (code, res, _backup(job_id, ".good"))   # break unrelated features silently); this build is kept
                yield _event("stage", stage="repairing",        # if the fix breaks it
                             message=f"Checking changes outside the marked parts: {', '.join(list(outside)[:4])}")
                r = await continue_edit(r["state"], _scope_message(outside), client=client)
                if r["code"] == code:             # the model says the changes are needed: keep the build
                    break
                code = r["code"]
                continue
            if attempt >= MAX_BUILD_REPAIRS:
                break
            feedback = (f"BUILD FAILED\n{res.get('error')}\n{(res.get('traceback') or '')[-2500:]}" if not res.get("ok")
                        else "The edited model built, but measuring it found problems the edit introduced:\n- "
                        + "\n- ".join(introduced))
            yield _event("stage", stage="repairing", message=feedback.splitlines()[0][:120])
            r = await continue_edit(r["state"], feedback, client=client)
            code = r["code"]
        if not res.get("ok") and good is not None:   # the scope fix broke it: the clean build before it
            code, res, gdir = good
            _restore(job_id, gdir)
        if not res.get("ok"):
            _restore(job_id, backup)
            finished = True
            yield _event("error", message=f"The edit didn't build ({res.get('error')}). Kept the previous model.")
            return
        renders = await render_job(job_id, res)
        await printability_job(job_id, res)
        edits = (prev.get("edits") or []) + [{"instruction": (bundle.get("text") or "")[:500], "summary": summary,
                                              "annotation": {k: bundle.get(k) for k in ("marks", "pins", "selected", "camera")
                                                             if bundle.get(k)}}]
        payload = _finalize_job(job_id, prev, code, res, renders, label=f"annotation: {(bundle.get('text') or '')[:50]}",
                                edits=edits, edit_mode=mode,
                                edit_scope={"marked": sorted(scope),
                                            "changed": changed_parts(before_sig, part_signatures(res)) if before_sig else None})
        payload["timings"] = _timings()
        finished = True
        yield _event("result", **payload, edit_summary=summary)
    finally:
        if not finished:                            # an error or a disconnect mid-edit: the previous files back
            restore_job_files(job_id, backup)


# ---------------------------------------------------------------------------
# Form polish: the generator reviews its own per-part drawings and revises (docs/CAD_RESEARCH.md: 6/6 blind wins)
# ---------------------------------------------------------------------------

POLISH_INSTRUCTION = (
    "Design review from first principles. The attached images are the colour render and the dimensioned engineering "
    "drawing of each printed part (red FORM notes flag near-flush steps and scattered radii). FIRST, in the DESIGN "
    "SPEC, list each printed part's requirements: functional (what it must do: loads and their path, motions and "
    "clearances, interfaces and fasteners, what a hand or finger touches) and non-functional (strength and stiffness, "
    "printability and orientation, assembly and service access, weight, ergonomics and comfort, safety: sharp edges "
    "and pinch points, looks). Then judge the part against that list: a sharp edge where skin presses or an undersized "
    "grip is a defect before any styling. Then, as a product designer, find "
    "where a printed part reads as primitives stuck together: a block butted onto a plate without a blend, a "
    "near-flush step, a raw sharp box where a product would be rounded (break every outside edge: pcad.edge_break), a pointless lip or notch, a boss or foot "
    "stuck on instead of grown out of the body, inconsistent radii. Then revise the code so each printed part is "
    "one designed body: its outer form from one profile (sketch, extrude, loft, rounded_plate) with the features cut "
    "from it, local features joined with blend_union, one small family of radii, near-constant walls. Keep EVERY "
    "requested dimension, hole, interface and clearance, keep the parts / JOINTS / ASSEMBLY structure, and do not "
    "change purchased parts. Never trade a functional requirement for looks. In the DESIGN SPEC, list the form changes "
    "you made and the requirement each one serves.")


def _polish_sheets(job_id: str, limit: int = 6) -> List[Path]:
    """Review material for one polish round: the colour render plus a drawing per unique printed part (or the
    single-part drawing)."""
    out = job_dir(job_id)
    res = json.loads((out / "result.json").read_text()) if (out / "result.json").exists() else {}
    imgs: List[Path] = [out / "render.png"] if (out / "render.png").exists() else []
    parts = [p for p in (res.get("parts") or []) if isinstance(p, dict) and not p.get("purchased") and p.get("step")]
    if len(parts) <= 1:
        if (out / "drawing.png").exists():
            imgs.append(out / "drawing.png")
        return imgs
    seen = set()
    for p in parts:
        key = tuple(sorted(round(v, 1) for v in (p.get("bbox") or [0, 0, 0])[:3])) if p.get("bbox") else p["name"]
        if key in seen:
            continue
        seen.add(key)
        try:
            part_drawing(job_id, p["name"])
            imgs.append(out / f"dwg_{_safe_part(p['name'])}.png")
        except Exception:
            continue
        if len(imgs) >= limit + 1:
            break
    return imgs


async def polish_stream(job_id: str, rounds: int = 2) -> AsyncGenerator[str, None]:
    """Form polish: ``rounds`` design-review rounds, each sending the render and the per-part drawings with a
    product-designer critique-and-revise instruction through edit_stream (so every round is rebuilt, repaired from
    measurements, and rolled back if it breaks)."""
    for r in range(1, max(1, min(rounds, 3)) + 1):
        yield _event("stage", stage="polish", message=f"Design review round {r}: drawing every printed part...")
        imgs = await asyncio.to_thread(_polish_sheets, job_id)
        failed = False
        async for ev in edit_stream(job_id, POLISH_INSTRUCTION, images=imgs):
            if '"type": "error"' in ev:
                failed = True
            yield ev
        if failed:
            return
