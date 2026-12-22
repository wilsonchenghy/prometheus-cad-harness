"""
"Finalize it": takes a design from a good first version to a finished product, or says exactly what stops it. One command
runs every check signing needs, each only if its last result is older than the design, and prints ONE list, worst first;
the agent fixes from the top, rebuilds and runs it again until it says READY, looks at the sheets, signs. Why: each check
was a command the agent had to remember, and none asked if it looks finished - a design was called done at whatever
quality its designer stopped at (the owner, Dec 22: "shouldn't the harness push towards the greatest standard, once the
user says finalize it").

    python -m cad_bench.finalize DESIGN.sc [--only finish]

DESIGN.finalize.json: {"motors": "J1$=DM4340,...", "signoff": ["--density", "...", "--payload", "1.0", ...]}
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
#   (step, the file it leaves, the lines worth showing, what they mean for the design)
STEPS = [("fit", ".fit.json", r"^(FIT|SCREW|MOUNT|SWEEP)", "does not go together"),
         ("strength", ".strength.json", r"^(WEAK|NOT CHECKED)", "too weak"),
         ("make", ".make.md", r"^MAKE ", "cannot be made"),
         ("finish", ".finish_report.json", r"^(MECHANISM|EDGE|SCREWS)", "does not look finished")]


def stale(design, suffix) -> bool:
    f = Path(str(design).rsplit(".sc", 1)[0] + suffix)
    return not f.exists() or f.stat().st_mtime < Path(design).stat().st_mtime


def clean(design, step, suffix) -> bool:
    if stale(design, suffix):
        return False
    t = Path(str(design).rsplit(".sc", 1)[0] + suffix).read_text()
    return "## To fix" not in t if step == "make" else not json.loads(t)["findings"] if step == "finish" else bool(json.loads(t).get("ok"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    cf_ = Path(a.design.rsplit(".sc", 1)[0] + ".finalize.json")
    cfg = json.loads(cf_.read_text()) if cf_.exists() else {}
    mod = {"fit": ["cad_bench.fit_audit", a.design, "--steps", "6"], "make": ["cad_bench.make_check", a.design],
           "strength": ["cad_bench.strength_check", a.design, "--motors", cfg.get("motors", "")], "finish": ["cad_bench.finish_check", a.design]}

    def run(st):
        t = time.time()
        r = subprocess.run([sys.executable, "-m", *mod[st[0]]], capture_output=True, text=True, cwd=str(ROOT))
        return st, r, time.time() - t
    todo = [s for s in STEPS if a.only in s[0] and not clean(a.design, s[0], s[1])]
    out = []
    for batch in ([s for s in todo if s[0] in ("make", "finish")], [s for s in todo if s[0] == "fit"],       # (the fit audit
                  [s for s in todo if s[0] == "strength"]):                                                 #  and the FEA alone:
        with ThreadPoolExecutor(2) as ex:                                                                   #  each takes every core)
            for st, r, s in ex.map(run, batch):
                ls = [x for x in r.stdout.splitlines() if re.match(st[2], x)]
                if r.returncode and not ls:
                    ls = [(r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else "failed"]
                out.append((st, ls))
                print(f"{st[0]:9s} {'clean' if not ls else f'{len(ls)} to fix'}  ({s:.0f} s)", flush=True)
    for s in STEPS:
        if s not in todo and a.only in s[0]:
            print(f"{s[0]:9s} clean (since the last build)")
    n = 0
    for st in STEPS:                                   # (a part that does not fit before one that is not pretty)
        for x in next((ls for q, ls in out if q == st), []):
            n += 1
            print(f"{n:3d}. {st[3]}: {x.strip()[:200]}")
    if n:
        print(f"NOT FINAL: {n} to fix, from the top; rebuild; run this again")
        return 1
    from cad_bench.signoff import review_problems
    left = review_problems(a.design)
    for x in left:
        print("  still:", x)
    print("READY: look at the sheets, write .finish.md and .review.md, then: python -m cad_bench.signoff " +
          " ".join([a.design, "--motors", repr(cfg.get("motors", "")), *(repr(x) for x in cfg.get("signoff", []))]) if left else
          "READY to sign: python -m cad_bench.signoff ... --sign --statement")
    return 0


if __name__ == "__main__":
    sys.exit(main())
