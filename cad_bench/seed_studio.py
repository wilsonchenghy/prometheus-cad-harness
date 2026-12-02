"""Seed Prometheus Studio's example gallery with a benchmark run's programs.

    python -m cad_bench.seed_studio a0

Builds each Arena program into occ_artifacts/studio/ex-<task id>/ with its
title, tier and prompt, so the Studio page can open it (parameters, drawing,
STEP download) without a model call.
"""
import asyncio
import sys
from pathlib import Path

from cad_bench.arena import TASKS
from occ_services import studio

GEN = Path(__file__).resolve().parent / "generations"


def _joints_from_checks(task, code: str, flip: bool = False) -> str:
    """Programs written before JOINTS existed: derive the declaration from the task's rotate_free checks."""
    if "JOINTS" in code:
        return code
    js = []
    for c in task.checks:
        if c.get("type") == "rotate_free" and not c.get("skip"):
            angles = c["angles"]
            if flip and c.get("either_sign"):
                angles = [-a for a in angles]
            lo, hi = min(0, *angles), max(0, *angles)
            js.append({"part": c["part"], "about": c["about"], "range": [lo, hi], "carry": c.get("carry", [])})
    if not js:
        return code
    return code + f"\n# joints (added for the Studio demo from the benchmark's motion checks)\nJOINTS = {js!r}\n"


async def main(run: str, ids=None):
    for t in TASKS:
        p = GEN / run / f"{t.id}.py"
        if not p.exists() or (ids and t.id not in ids):
            continue
        code = _joints_from_checks(t, p.read_text())
        r = await studio.rebuild(f"ex-{t.id}", code, title=f"{t.id} · {t.title}", prompt=t.prompt, tier=t.tier)
        if any(not j.get("ok", True) for j in (r.get("joints") or [])):
            flipped = _joints_from_checks(t, p.read_text(), flip=True)
            if flipped != code:   # the check allowed either opening direction: try the other one
                r = await studio.rebuild(f"ex-{t.id}", flipped, title=f"{t.id} · {t.title}", prompt=t.prompt, tier=t.tier)
        print(t.id, "ok" if r.get("ok") else f"FAILED {r.get('error')}")


if __name__ == "__main__":
    asyncio.run(main(sys.argv[1] if len(sys.argv) > 1 else "a0", sys.argv[2:]))
