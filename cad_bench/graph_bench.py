"""
The check graph's benchmark: a design's quick-tier round under the old loop and under the check graph, three rounds
each: a cold one (empty store), the same program again, and the program with an edit. Prints one JSON line per round
and a summary; exits 1 if the graph's feedback differs from the old loop's on any round.

    python -m cad_bench.graph_bench prog.py --set BAT_Y=37.5 [--set ...] [--full] [--jobs 4] [--only graph]

Each round goes through the sandboxed runner exactly as agent_build does (studio.build); ``checks_s`` is the checks'
share of the round (the runner's timings minus the program, the exports and the model export), ``build_s`` the whole
round. The store is a fresh folder per engine, so the first round is cold.
"""
from __future__ import annotations

import asyncio
import contextlib
import json
import re
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))

with contextlib.redirect_stdout(sys.stderr):
    from occ_services import check_plan, studio  # noqa: E402

NOT_CHECKS = ("program", "mass", "export_model_and_report", "balance", "checks_wall")


def apply_edits(text: str, edits) -> str:
    for k, v in edits:
        pat = re.compile(rf"^({re.escape(k)}\s*=\s*)([^#\n]*?)(\s*(#.*)?)$", re.M)
        if not pat.search(text):
            raise SystemExit(f"graph_bench: no top-level '{k} = ...' in the program")
        text = pat.sub(lambda m: m.group(1) + v + m.group(3), text, count=1)
    return text


def _round(code: str, engine: str, store: str, quick: bool, jobs) -> dict:
    out = Path(tempfile.mkdtemp(prefix="graphbench_"))
    _TMP.append(out)
    plan = check_plan.plan_for(code)
    flags = {**plan.job_flags(), "check_graph": engine, "check_store": store}
    if jobs:
        flags["check_jobs"] = int(jobs)
    t = time.time()
    res = asyncio.run(studio.build(code, out, quick=quick, flags=flags))
    wall = time.time() - t
    if not res.get("ok"):
        return {"ok": False, "error": res.get("error"), "wall_s": round(wall, 1)}
    sp = check_plan.split(res, plan, studio.check_feedback)
    tm = res.get("timings") or {}
    checks = tm.get("checks_wall") if "checks_wall" in tm else sum(v for k, v in tm.items() if k not in NOT_CHECKS)
    cg = res.get("check_graph") or {}
    return {"ok": True, "build_s": round(wall, 1), "checks_s": round(float(checks), 2),
            "program_s": tm.get("program"), "feedback": sp["feedback"], "advisory": sp["advisory"],
            "ran": cg.get("ran"), "cached": cg.get("cached"), "cpu_s": cg.get("cpu_s")}


def main(argv) -> int:
    args = [a for a in argv if not a.startswith("--")]
    edits = [tuple(argv[i + 1].split("=", 1)) for i, a in enumerate(argv) if a == "--set"]
    args = [a for a in args if not any(a == f"{k}={v}" for k, v in edits)]
    opt = lambda k: next((argv[i + 1] for i, a in enumerate(argv) if a == f"--{k}"), None)
    engines = (opt("only"),) if opt("only") else ("legacy", "graph")
    code = Path(args[0]).read_text()
    edited = apply_edits(code, edits) if edits else None
    quick = "--full" not in argv
    rows = {}
    for eng in engines:
        store = tempfile.mkdtemp(prefix=f"graphbench_store_{eng}_")
        _TMP.append(Path(store))
        for name, src in (("cold", code), ("same", code), ("edit", edited)):
            if src is None:
                continue
            r = _round(src, "0" if eng == "legacy" else "1", store, quick, opt("jobs"))
            rows[(eng, name)] = r
            print(json.dumps({"engine": eng, "round": name, **{k: v for k, v in r.items() if k not in ("feedback", "advisory")},
                              "n_feedback": len(r.get("feedback") or []), "n_advisory": len(r.get("advisory") or [])}),
                  flush=True)
    bad = []
    if len(engines) == 2:
        for name in ("cold", "same", "edit"):
            a, b = rows.get(("legacy", name)), rows.get(("graph", name))
            if a and b and (a.get("feedback") != b.get("feedback") or a.get("advisory") != b.get("advisory")):
                bad.append(name)
    summary = {"prog": args[0], "edits": edits, "same_feedback": not bad, "differs": bad,
               **{f"{e}_{n}_checks_s": rows[(e, n)].get("checks_s") for e, n in rows},
               **{f"{e}_{n}_build_s": rows[(e, n)].get("build_s") for e, n in rows}}
    print(json.dumps(summary))
    return 1 if bad else 0


_TMP: list = []                                         # each round's folder and each engine's store: removed after


if __name__ == "__main__":
    try:
        rc = main(sys.argv[1:])
    finally:
        import shutil
        for d in _TMP:
            shutil.rmtree(d, ignore_errors=True)
    sys.exit(rc)
