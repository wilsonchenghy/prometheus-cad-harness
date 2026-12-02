"""
Parametric robustness: do generated programs survive parameter edits?

    python -m cad_bench.param_robust <run> [ids...] [--scales 0.8,1.2]

Studio shows every UPPER_CASE parameter as an editable field, so a program that
only builds at its original values is a poor parametric model. For each
program in generations/<run>, each numeric parameter is scaled by each factor
(one at a time), the program is rebuilt by the production runner, and the
variant is scored:

  build   - the runner produced a model
  clean   - it also has no production feedback (SPEC aside, which is expected
            to change with the parameters): no disconnected solids, no
            interference, no inverted/invalid solids, joints still clear,
            nothing floating

Results go to results/<run>/param_robust.json.
"""

import asyncio
import json
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

BENCH = Path(__file__).resolve().parent
sys.path.insert(0, str(BENCH.parent))


def _variant(args):
    code, name, factor = args
    from occ_services import studio
    params = {p["name"]: p["value"] for p in studio.extract_params(code)}
    if name not in params or not isinstance(params[name], (int, float)) or params[name] == 0:
        return None
    new = params[name] * factor
    if float(params[name]).is_integer() and abs(params[name]) >= 3:     # counts (teeth, holes) stay integers
        new = round(new)
        if new == params[name]:
            return None
    src = studio.apply_params(code, {name: new})
    with tempfile.TemporaryDirectory() as tmp:
        res = asyncio.run(studio.build(src, Path(tmp)))
    if not res.get("ok"):
        return {"param": name, "factor": factor, "build": False, "clean": False, "problems": [str(res.get("error"))[:160]]}
    probs = [p for p in studio.check_feedback(res) if not p.startswith("SPEC mismatch")]
    return {"param": name, "factor": factor, "build": True, "clean": not probs, "problems": [p[:160] for p in probs]}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    scales = [0.8, 1.2]
    for a in sys.argv[1:]:
        if a.startswith("--scales"):
            scales = [float(x) for x in a.split("=", 1)[1].split(",")]
    run, ids = args[0], set(args[1:])
    from occ_services import studio
    gen = BENCH / "generations" / run
    jobs, owners = [], []
    for p in sorted(gen.glob("*.py")):
        if ids and p.stem not in ids:
            continue
        code = p.read_text()
        for prm in studio.extract_params(code):
            for f in scales:
                jobs.append((code, prm["name"], f))
                owners.append(p.stem)
    out = {}
    with ProcessPoolExecutor(max_workers=4) as ex:
        for owner, r in zip(owners, ex.map(_variant, jobs)):
            if r is not None:
                out.setdefault(owner, []).append(r)
    rows = [r for v in out.values() for r in v]
    summ = {"programs": len(out), "variants": len(rows),
            "build_rate": round(sum(r["build"] for r in rows) / max(len(rows), 1), 3),
            "clean_rate": round(sum(r["clean"] for r in rows) / max(len(rows), 1), 3),
            "programs_all_clean": sum(all(r["clean"] for r in v) for v in out.values())}
    res_dir = BENCH / "results" / run
    res_dir.mkdir(parents=True, exist_ok=True)
    (res_dir / "param_robust.json").write_text(json.dumps({"summary": summ, "by_program": out}, indent=1))
    print(json.dumps(summ, indent=1))
    worst = sorted(out.items(), key=lambda kv: sum(not r["clean"] for r in kv[1]), reverse=True)[:8]
    for k, v in worst:
        bad = [r for r in v if not r["clean"]]
        if bad:
            print(k, f"{len(bad)}/{len(v)} unclean:", [(r["param"], r["factor"], (r["problems"] or [""])[0][:90]) for r in bad[:3]])


if __name__ == "__main__":
    main()
