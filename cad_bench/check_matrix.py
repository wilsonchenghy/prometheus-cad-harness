"""
The check matrix: every reference design against every check, so a harness change is judged on all of them at once.

    python -m cad_bench.check_matrix run out.json [--only leader_arm,robot_dog] [--full] [--jobs 2]
    python -m cad_bench.check_matrix show out.json
    python -m cad_bench.check_matrix diff cad_bench/results/check_matrix_baseline.json out.json
    python -m cad_bench.check_matrix twins out.json      # each SolidCraft port against its build123d twin

The designs are listed in cad_bench/check_matrix.json (the owner's good ones: the leader arm, the early robot dog; an
early generated arm whose known problems must keep being found; small products). ``run`` builds each one (no render)
and records, per design: the blocking and advisory counts per check (occ_services/check_plan.py attributes every
feedback item to its check), the feedback texts and the seconds per phase. ``diff`` compares two runs and exits 1 when
a design got worse: it stopped building, or a check that was quiet on it now speaks. A check that stopped speaking is
listed too (was that the intent, or did the check go blind?). Run it before and after any change to a check, a
threshold or the plan, and paste the diff with the change: that is the proof it helped one design without costing
another. The committed baseline is cad_bench/results/check_matrix_baseline.json.
"""

from __future__ import annotations

import json
import re
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
SUITE = Path(__file__).with_suffix(".json")
KEY = 70                                                # an item is the same item if its first KEY characters are


def _one(d: dict, full: bool) -> dict:
    out = Path(tempfile.mkdtemp(prefix=f"cm_{d['name']}_"))
    env = {**os.environ, "STUDIO_BUILD_TIMEOUT": os.getenv("STUDIO_BUILD_TIMEOUT", "900"), **(d.get("env") or {})}
    t = time.time()
    p = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", d["prog"], str(out), "--no-render", "--no-view"]
                       + (["--full"] if full else []), cwd=BACKEND, env=env, capture_output=True, text=True)
    row = {"kind": d.get("kind"), "prog": d["prog"], "wall_s": round(time.time() - t, 1), "exit": p.returncode}
    try:
        s = json.loads(p.stdout)
    except Exception:
        return {**row, "ok": False, "error": (p.stderr or p.stdout)[-400:]}
    row.update(ok=bool(s.get("ok")), error=s.get("error"), tier=s.get("tier"), plan=s.get("plan"),
               by_check=s.get("by_check") or {}, feedback=s.get("feedback") or [], advisory=s.get("advisory") or [],
               timings=s.get("timings") or {})
    return row


def _heads(text: str) -> list:
    """The items one feedback line stands for: itself, or, for a grouped line ("[17 alike] ... The same for: a; b."),
    each of the alike items' first sentence. Compared by their first KEY characters (the advice at a message's end
    may be reworded) with the check's prefix ("Fastening: ") taken off."""
    t = re.sub(r"^\[\d+ alike\] ", "", text)
    pre = re.match(r"^[A-Z][A-Za-z ]*: ", t)
    pre = pre.group(0) if pre else ""
    first, _, rest = t.partition(" The same for: ")
    out = [re.split(r"(?<=[^.])\.\s", first, maxsplit=1)[0].rstrip(".")]      # first sentence, as grouping keeps
    if rest:
        out += [s_.strip().rstrip(".") for s_ in rest.split("; ")]
    return [h[len(pre):][:KEY] if h.startswith(pre) else h[:KEY] for h in out]


def _present(item: str, lines: list) -> bool:
    have = {h for ln in lines for h in _heads(ln)}
    return all(h in have for h in _heads(item))


def run(out: str, only=None, full: bool = False, jobs: int = 2) -> dict:
    designs = [d for d in json.loads(SUITE.read_text())["designs"] if not only or d["name"] in only]
    with ThreadPoolExecutor(max(1, jobs)) as ex:                 # each build is its own process (2 fit in 16 GB)
        rows = list(ex.map(lambda d: _one(d, full), designs))
    res = {"tier": "full" if full else "quick", "designs": {d["name"]: r for d, r in zip(designs, rows)}}
    Path(out).write_text(json.dumps(res, indent=1))
    return res


def _counts(r: dict) -> dict:
    """{check: blocking count} of a row; rows from before by_check existed fall back to one 'feedback' column."""
    if r.get("by_check"):
        return {c: v["n"] for c, v in r["by_check"].items() if v.get("level") == "block"}
    return {"feedback": len(r["feedback"])} if r.get("feedback") else {}


def show(res: dict) -> str:
    ds = res["designs"]
    checks = sorted({c for r in ds.values() for c in (r.get("by_check") or {})})
    w = max(len(n) for n in ds) + 1
    lines = [f"{'design':<{w}} {'kind':<10} {'ok':<3} {'block':>5} {'advis':>5} {'wall_s':>7}  " + " ".join(checks)]
    for n, r in ds.items():
        cells = []
        for c in checks:
            v = (r.get("by_check") or {}).get(c)
            cells.append((f"{v['n']}{'a' if v['level'] == 'advisory' else ''}" if v else ".").rjust(len(c)))
        lines.append(f"{n:<{w}} {str(r.get('kind')):<10} {'y' if r.get('ok') else 'N':<3} {len(r.get('feedback') or []):>5} "
                     f"{len(r.get('advisory') or []):>5} {r.get('wall_s', 0):>7}  " + " ".join(cells))
    lines.append("(a = advisory under the design's INTENT / CHECKS; . = the check raised nothing)")
    return "\n".join(lines)


def diff(a: dict, b: dict) -> tuple:
    """(report lines, worse: bool) between two runs, design by design."""
    lines, worse = [], False
    for n, rb in b["designs"].items():
        ra = a["designs"].get(n)
        if ra is None:
            lines.append(f"{n}: new design (no baseline)")
            continue
        if ra.get("ok") and not rb.get("ok"):
            lines.append(f"{n}: WORSE: stopped building: {str(rb.get('error'))[:200]}")
            worse = True
            continue
        ca, cb = _counts(ra), _counts(rb)
        named = bool(ra.get("by_check") is not None and rb.get("by_check") is not None)
        if named:
            for c in sorted(set(ca) | set(cb)):
                x, y = ca.get(c, 0), cb.get(c, 0)
                if y > x:
                    lines.append(f"{n}: WORSE: {c} {x} -> {y}")
                    worse = True
                elif y < x:
                    lines.append(f"{n}: fewer: {c} {x} -> {y} (fixed, turned down by the plan, or gone blind? read them)")
        fa, fb = list(ra.get("feedback") or []), list(rb.get("feedback") or [])
        new = [f for f in fb if not _present(f, fa)]
        gone = [f for f in fa if not _present(f, fb)]
        if new and not named:
            worse = True
        lines += [f"{n}: {'WORSE: ' if not named else ''}+ {f[:160]}" for f in new[:6]]
        lines += [f"{n}: - {f[:160]}" for f in gone[:6]]
        ta, tb = ra.get("wall_s") or 0, rb.get("wall_s") or 0
        if ta and tb and abs(tb - ta) > max(10.0, 0.25 * ta):
            lines.append(f"{n}: time {ta:g} s -> {tb:g} s")
        if not (new or gone) and sum(ca.values()) == sum(cb.values()):
            lines.append(f"{n}: same ({len(fb)} blocking)")
    return lines, worse


def twins(res: dict, suite: dict = None) -> tuple:
    """(report lines, differ: bool): each design that names a ``twin`` (a SolidCraft port of a build123d design)
    against its twin in the same run: the same checks must speak, as often, with the same items. A port the harness
    judges differently from its original is not a port (docs/handoff/solidcraft.md)."""
    suite = suite or json.loads(SUITE.read_text())
    ds = res["designs"]
    lines, differ = [], False
    for d in suite["designs"]:
        t = d.get("twin")
        if not t or d["name"] not in ds:
            continue
        a, b = ds.get(t), ds[d["name"]]
        if a is None:
            lines.append(f"{d['name']}: its twin {t} is not in this run (run both: --only {t},{d['name']})")
            differ = True
            continue
        if bool(a.get("ok")) != bool(b.get("ok")):
            lines.append(f"{d['name']} vs {t}: DIFFER: builds {a.get('ok')} / {b.get('ok')}: {str(b.get('error') or a.get('error'))[:200]}")
            differ = True
            continue
        ca, cb = _counts(a), _counts(b)
        bad = [f"{c} {ca.get(c, 0)} / {cb.get(c, 0)}" for c in sorted(set(ca) | set(cb)) if ca.get(c, 0) != cb.get(c, 0)]
        fa, fb = list(a.get("feedback") or []), list(b.get("feedback") or [])
        only_a = [f for f in fa if not _present(f, fb)]
        only_b = [f for f in fb if not _present(f, fa)]
        adv = (len(a.get("advisory") or []), len(b.get("advisory") or []))
        if bad or only_a or only_b:
            differ = True
            lines.append(f"{d['name']} vs {t}: DIFFER: " + "; ".join(bad))
            lines += [f"   only {t}: {f[:160]}" for f in only_a[:6]]
            lines += [f"   only {d['name']}: {f[:160]}" for f in only_b[:6]]
        else:
            lines.append(f"{d['name']} vs {t}: same ({len(fb)} blocking, advisory {adv[1]} / {adv[0]}, "
                         f"{b.get('wall_s', 0):g} s / {a.get('wall_s', 0):g} s)")
    return lines, differ


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = lambda k, d=None: next((sys.argv[i + 1] for i, x in enumerate(sys.argv) if x == f"--{k}" and i + 1 < len(sys.argv)), d)
    a = [x for x in a if x not in (opt("only"), opt("jobs"))]
    if a and a[0] == "run":
        print(show(run(a[1], only=(opt("only") or "").split(",") if opt("only") else None, full="--full" in sys.argv,
                       jobs=int(opt("jobs", "2")))))
    elif a and a[0] == "show":
        print(show(json.loads(Path(a[1]).read_text())))
    elif a and a[0] == "diff":
        ls, bad = diff(json.loads(Path(a[1]).read_text()), json.loads(Path(a[2]).read_text()))
        print("\n".join(ls) + ("\nWORSE on at least one design" if bad else "\nno design got worse"))
        sys.exit(1 if bad else 0)
    elif a and a[0] == "twins":
        ls, bad = twins(json.loads(Path(a[1]).read_text()))
        print("\n".join(ls) + ("\nat least one port is judged differently from its twin" if bad else "\nevery port is judged as its twin"))
        sys.exit(1 if bad else 0)
    else:
        print(__doc__)
        sys.exit(2)
