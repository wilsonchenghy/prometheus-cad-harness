"""
Functional CAD benchmark: does the design WORK, not only does it look like the reference.

Public text-to-CAD benchmarks (Text2CAD, Text2CAD-Bench, CADPrompt, BenchCAD) score a single part by geometric match
to a ground-truth model. They cannot tell a pan-tilt whose turret hangs on the servo spline from one with a thrust
bearing, or a gearbox that meshes from one that jams. Each task here is a brief plus machine-checkable requirements
(cad_bench/briefs/functional/tasks.json), scored from the harness's FULL tier on the built program:

  builds        the program builds
  clean         the full tier returns zero feedback (collisions over the motion, CNC/print, bolts, form, ...)
  bought        bought parts named as the brief requires (count of PURCHASED names matching a pattern)
  range         a JOINT or MOTION parameter covers [lo, hi] (degrees) with every pose clear
  output_span   an OUTPUTS value (matched by name) spans <= min_le .. >= max_ge over the motion
  ratio         MOTION parameter / OUTPUTS angle within [lo, hi] (a gear ratio)
  actuators_ok  ACTUATORS declared (at least count) and every one within its stall torque and speed
  snap          a SNAP_PAIRS latch checked over its engagement
  size_min      overall size at least [x, y, z] (sorted)
  support_ok    SUPPORT: the CG inside the feet
  cnc           machined parts declared (PROCESS cnc3) so their machinability is checked
  structure_ok  a STRUCTURE load case of at least min_force_N, every case within yield / safety

What it cannot score (and a blind review must): load paths the program does not declare, looks, likeness, and whether
declared OUTPUTS are honest (the program computes them). Keep the requirements to what the brief states.

    python -m cad_bench.functional_bench score TASK program.py out_dir     # score one design -> JSON line
    python -m cad_bench.functional_bench run SYSTEM [TASK ...]             # generate from the brief (needs the API)
          SYSTEM: fast (the app's generate loop) | agent (agent mode)
    python -m cad_bench.functional_bench table results.jsonl               # markdown table
"""

from __future__ import annotations

import asyncio
import json
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))

TASKS = Path(__file__).with_name("briefs") / "functional" / "tasks.json"


def load_tasks() -> dict:
    return {t["id"]: t for t in json.loads(TASKS.read_text())["tasks"]}


def _motion_by_param(s: dict) -> dict:
    by = {}
    for m in s.get("motion") or []:
        if isinstance(m, dict) and isinstance(m.get("value"), (int, float)):
            by.setdefault(m.get("param"), []).append(m)
    return by


def _outputs(s: dict, pattern: str) -> dict:
    """{output name: [values over every pose]} for OUTPUTS names matching the pattern."""
    out = {}
    for m in s.get("motion") or []:
        for k, v in ((m or {}).get("outputs") or {}).items():
            if re.search(pattern, k, re.I) and isinstance(v, (int, float)):
                out.setdefault(k, []).append(float(v))
    return out


def check(req: dict, s: dict, res: dict) -> tuple:
    """-> (passed, evidence)"""
    k = req["kind"]
    if k == "builds":
        return bool(s.get("ok")), s.get("error") or "built"
    if not s.get("ok"):
        return False, "did not build"
    if k == "clean":
        fb = s.get("feedback") or []
        return not fb, f"{len(fb)} feedback item(s)" + (f": {fb[0][:90]}" if fb else "")
    if k == "bought":
        names = [n for n in s.get("purchased") or [] if re.search(req["match"], n, re.I)]
        return len(names) >= req.get("count", 1), f"{len(names)} matching: {names[:4]}"
    if k == "range":
        lo, hi = req["covers"]
        for j in s.get("joints") or []:
            r = j.get("range") or []
            if len(r) == 2 and min(r) <= lo + 1e-6 and max(r) >= hi - 1e-6 and j.get("ok"):
                return True, f"joint {j.get('joint')} {r} swept clear"
        for prm, ms in _motion_by_param(s).items():
            vals = [m["value"] for m in ms]
            if min(vals) <= lo + 1e-6 and max(vals) >= hi - 1e-6:
                ok = all(m.get("ok") for m in ms)
                return ok, f"MOTION {prm} {min(vals):g}..{max(vals):g}" + ("" if ok else " (a pose collides)")
        return False, "no joint or MOTION parameter covers it"
    if k == "output_span":
        outs = _outputs(s, req["match"])
        for name, vals in outs.items():
            if min(vals) <= req["min_le"] and max(vals) >= req["max_ge"]:
                return True, f"{name} {min(vals):g}..{max(vals):g}"
        return False, ("no OUTPUTS match" if not outs else
                       "; ".join(f"{n} {min(v):g}..{max(v):g}" for n, v in outs.items()))
    if k == "ratio":
        lo, hi = req["between"]
        best = None
        for prm, ms in _motion_by_param(s).items():
            ms = sorted(ms, key=lambda m: m["value"])
            for name in (ms[-1].get("outputs") or {}):
                if not re.search(r"deg|angle|turn|rev", name, re.I):
                    continue
                pts = [(m["value"], (m.get("outputs") or {}).get(name)) for m in ms]
                pts = [p for p in pts if isinstance(p[1], (int, float))]
                if len(pts) >= 2 and abs(pts[-1][1] - pts[0][1]) > 1e-9:
                    r = abs((pts[-1][0] - pts[0][0]) / (pts[-1][1] - pts[0][1]))
                    if best is None or abs(r - (lo + hi) / 2) < abs(best[0] - (lo + hi) / 2):
                        best = (r, f"{prm} / {name} = {r:.2f}")
        return (best is not None and lo <= best[0] <= hi), (best[1] if best else "no angle OUTPUT to measure a ratio")
    if k == "actuators_ok":
        acts = s.get("actuators") or []
        bad = [a for a in acts if a.get("error") or a.get("problems")]
        return len(acts) >= req.get("count", 1) and not bad, (f"{len(acts)} declared" + (
            f"; {bad[0].get('param')}: {(bad[0].get('error') or bad[0].get('problems'))}"[:120] if bad else ""))
    if k == "snap":
        snaps = [m for m in s.get("motion") or [] if isinstance(m, dict) and m.get("snap")]
        return bool(snaps) and all(m.get("ok") for m in snaps), f"{len(snaps)} pose(s) with a snap check"
    if k == "size_min":
        got = sorted(res.get("model_bbox") or [0, 0, 0])
        need = sorted(req["size"])
        return all(g >= n - 0.01 for g, n in zip(got, need)), f"size {[round(g, 1) for g in got]}"
    if k == "support_ok":
        sp = s.get("support")
        if not sp:
            return False, "no SUPPORT declared"
        rows = sp if isinstance(sp, list) else [sp]
        ok = all((r.get("ok", True) and not r.get("error")) for r in rows if isinstance(r, dict))
        return ok, json.dumps(rows)[:120]
    if k == "cnc":
        return bool(s.get("cnc")), f"{len(s.get('cnc') or {})} machined part(s) checked"
    if k == "structure_ok":
        cases = [c for c in s.get("structure") or [] if isinstance(c, dict)]
        big = [c for c in cases if sum(x * x for x in (c.get("F_N") or [0, 0, 0])) ** 0.5 >= req["min_force_N"] - 0.01]
        bad = [c for c in cases if c.get("error") or c.get("problems") or (c.get("margin") or 0) < 1.0]
        return bool(big) and not bad, (f"{len(cases)} case(s), min margin "
                                       f"{min((c.get('margin') or 0) for c in cases):.2f}" if cases else "no STRUCTURE declared")
    return False, f"unknown requirement {k}"


async def _full_build(code: str, out: Path) -> tuple:
    from occ_services import studio
    from cad_bench.agent_build import summarize
    out.mkdir(parents=True, exist_ok=True)
    res = await studio.build(code, out, quick=False)
    s = {"ok": bool(res.get("ok")), "error": res.get("error")}
    if res.get("ok"):
        summarize(res, s)
    return s, res


def score(task_id: str, code: str, out: Path, system: str = "") -> dict:
    task = load_tasks()[task_id]
    t = time.time()
    s, res = asyncio.run(_full_build(code, out))
    rows = []
    for r in task["reqs"]:
        ok, ev = check(r, s, res)
        rows.append({"kind": r["kind"], "why": r.get("why", r["kind"]), "pass": ok, "evidence": ev})
    n = sum(r["pass"] for r in rows)
    return {"task": task_id, "system": system, "score": round(n / len(rows), 3), "passed": n, "of": len(rows),
            "reqs": rows, "build_s": round(time.time() - t, 1), "feedback": s.get("feedback") or [],
            "structure": s.get("structure"), "bolts": s.get("bolts"), "timings": res.get("timings")}


async def _generate(system: str, brief: str, out: Path) -> str:
    """Design from the brief with one of the app's loops; returns the final program ('' on failure)."""
    from occ_services import studio
    if system == "agent":
        from occ_services.agent_mode import agent_stream
        gen = agent_stream(brief)
    elif system == "fast":
        gen = studio.generate_stream(brief)
    else:
        raise SystemExit(f"unknown system {system}")
    code, log = "", []
    async for chunk in gen:
        if not chunk.startswith("data: "):
            continue
        ev = json.loads(chunk[6:])
        log.append({k: v for k, v in ev.items() if k in ("type", "stage", "message")})
        if ev.get("type") in ("result", "preview") and ev.get("code"):
            code = ev["code"]
    out.mkdir(parents=True, exist_ok=True)
    (out / "events.json").write_text(json.dumps(log, indent=1))
    return code


def main(argv) -> int:
    if not argv:
        print(__doc__)
        return 1
    cmd = argv[0]
    if cmd == "score":
        task, prog, out = argv[1], argv[2], Path(argv[3])
        print(json.dumps(score(task, Path(prog).read_text(), out, system=Path(prog).stem)))
        return 0
    if cmd == "run":
        system, ids = argv[1], argv[2:] or list(load_tasks())
        root = Path("cad_bench/generations/functional") / system
        for tid in ids:
            t0 = time.time()
            code = asyncio.run(_generate(system, load_tasks()[tid]["brief"], root / tid))
            (root / f"{tid}.py").write_text(code)
            row = score(tid, code, root / tid / "full", system=system) if code else \
                {"task": tid, "system": system, "score": 0.0, "passed": 0, "of": len(load_tasks()[tid]["reqs"]), "reqs": []}
            row["gen_s"] = round(time.time() - t0, 1)
            with open(root.parent / "results.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")
            print(json.dumps({k: row[k] for k in ("task", "system", "score", "passed", "of")}))
        return 0
    if cmd == "table":
        rows = [json.loads(line) for line in Path(argv[1]).read_text().splitlines() if line.strip()]
        systems = sorted({r["system"] for r in rows})
        tasks = list(dict.fromkeys(r["task"] for r in rows))
        cell = {(r["task"], r["system"]): r for r in rows}
        print("| task | " + " | ".join(systems) + " |")
        print("|---|" + "---|" * len(systems))
        for t in tasks:
            print(f"| {t} | " + " | ".join(f"{cell[(t, s)]['passed']}/{cell[(t, s)]['of']}" if (t, s) in cell else "-"
                                             for s in systems) + " |")
        tot = {s: (sum(cell[(t, s)]["passed"] for t in tasks if (t, s) in cell),
                   sum(cell[(t, s)]["of"] for t in tasks if (t, s) in cell)) for s in systems}
        print("| **total** | " + " | ".join(f"**{a}/{b}**" for a, b in tot.values()) + " |")
        return 0
    print(__doc__)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
