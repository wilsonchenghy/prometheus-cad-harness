"""
A/B of the repair reply format (full program vs SEARCH/REPLACE blocks) on real check-repair turns, with a stand-in
model (a person or an agent playing the Studio model, as in app_loop_sim: it reads the system prompt and the turn,
answers with one reply, never runs code).

    python -m cad_bench.repair_format_ab prep WORK prog.py [prog.py ...]   -> WORK/<name>/{system,turn_full,turn_blocks}.txt
    (the stand-in answers turn_full.txt -> reply_full.md and turn_blocks.txt -> reply_blocks.md)
    python -m cad_bench.repair_format_ab prep-edit WORK prog.py "instruction" ["request"]  -> an edit case
    python -m cad_bench.repair_format_ab score WORK                         -> builds both replies, compares findings

A case is a program whose full-tier build has check findings; the turn is exactly what generate_stream sends for a
check repair (REPAIR_PROMPT_V2 with the findings and the measured sizes; + genloop.EDIT_BLOCKS_FORMAT for blocks).
Score per reply: applied?, built?, findings before -> after (fixed / remaining / introduced), reply size.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

with contextlib.redirect_stdout(sys.stderr):
    from occ_services import genloop, studio  # noqa: E402
from occ_services.ai_prompts_v2 import BUILD123D_SYSTEM_PROMPT_V2, EDIT_PROMPT_V2, REPAIR_PROMPT_V2  # noqa: E402


def _feedback(res) -> str:
    problems = studio.check_feedback(res)
    measured = (res.get("spec_report") or {}).get("measured", {})
    return ("The model built, but measuring it found problems:\n- " + "\n- ".join(problems)
            + f"\n\nMeasured: {json.dumps(measured)}")


def prep(work: Path, progs) -> None:
    for prog in progs:
        prog = Path(prog)
        d = work / prog.stem
        d.mkdir(parents=True, exist_ok=True)
        code = prog.read_text()
        res = asyncio.run(studio.build(code, d / "before"))
        if not res.get("ok"):
            print(f"{prog.stem}: does not build, skipped ({res.get('error')})")
            continue
        problems = studio.check_feedback(res)
        if not problems:
            print(f"{prog.stem}: no findings, skipped")
            continue
        turn = REPAIR_PROMPT_V2.format(feedback=_feedback(res), code=code)
        (d / "system.txt").write_text(BUILD123D_SYSTEM_PROMPT_V2)
        (d / "code.py").write_text(code)
        (d / "turn_full.txt").write_text(turn)
        (d / "turn_blocks.txt").write_text(turn + "\n\n" + genloop.EDIT_BLOCKS_FORMAT)
        (d / "findings_before.json").write_text(json.dumps(problems, indent=1))
        print(f"{prog.stem}: {len(problems)} findings -> {d}")


def prep_edit(work: Path, prog: str, instruction: str, prompt: str = "") -> None:
    """An EDIT case: the turn edit_stream sends for ``instruction`` (EDIT_PROMPT_V2; + blocks format for blocks)."""
    prog = Path(prog)
    d = work / f"edit_{prog.stem}"
    d.mkdir(parents=True, exist_ok=True)
    code = prog.read_text()
    res = asyncio.run(studio.build(code, d / "before"))
    if not res.get("ok"):
        print(f"{prog.stem}: does not build ({res.get('error')})")
        return
    measured = json.dumps({"size": res.get("model_bbox"), "volume": res.get("model_volume"),
                           "solids": res.get("model_solid_count")})
    turn = EDIT_PROMPT_V2.format(prompt=prompt, instruction=instruction, measured=measured, code=code)
    (d / "system.txt").write_text(BUILD123D_SYSTEM_PROMPT_V2)
    (d / "code.py").write_text(code)
    (d / "instruction.txt").write_text(instruction)
    (d / "turn_full.txt").write_text(turn)
    (d / "turn_blocks.txt").write_text(turn + "\n\n" + genloop.EDIT_BLOCKS_FORMAT)
    (d / "findings_before.json").write_text(json.dumps(studio.check_feedback(res), indent=1))
    print(f"{prog.stem}: edit case -> {d}")


def score(work: Path) -> None:
    rows = []
    for d in sorted(p for p in work.iterdir() if (p / "code.py").exists()):
        code = (d / "code.py").read_text()
        before = json.loads((d / "findings_before.json").read_text())
        for arm in ("full", "blocks"):
            rp = d / f"reply_{arm}.md"
            if not rp.exists():
                continue
            text = rp.read_text()
            new, errs = genloop.code_from_reply(text, code, studio.extract_code)
            row = {"case": d.name, "arm": arm, "reply_chars": len(text), "used_blocks": genloop.has_edit_blocks(text),
                   "applied": bool(new), "apply_errors": errs}
            if new:
                (d / f"after_{arm}.py").write_text(new)
                res = asyncio.run(studio.build(new, d / f"after_{arm}"))
                row["built"] = bool(res.get("ok"))
                if res.get("ok"):
                    after = studio.check_feedback(res)
                    introduced = studio.new_findings(before, after)
                    row.update(before=len(before), after=len(after), introduced=len(introduced),
                               fixed=len(before) - (len(after) - len(introduced)), findings_after=after)
                else:
                    row["error"] = (res.get("error") or "")[:300]
            rows.append(row)
            print(json.dumps({k: v for k, v in row.items() if k != "findings_after"}))
    (work / "score.json").write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    cmd, work = sys.argv[1], Path(sys.argv[2])
    if cmd == "prep":
        prep(work, sys.argv[3:])
    elif cmd == "prep-edit":
        prep_edit(work, sys.argv[3], sys.argv[4], sys.argv[5] if len(sys.argv) > 5 else "")
    else:
        score(work)
