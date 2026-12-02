"""
The app's generation loop (studio.generate_stream) with a person or agent standing in for the API call: A/B the app
loop against the agent loop without an API key.

    python -m cad_bench.app_loop_sim init WORK "prompt"      -> WORK/system_prompt.txt, WORK/turn_01_user.txt
    python -m cad_bench.app_loop_sim reply WORK response.md   -> builds, checks, writes the next user turn
    python -m cad_bench.app_loop_sim critique WORK review.json -> (after a CRITIQUE turn) the critic's reply

The stand-in plays the model exactly: it reads system_prompt.txt and each turn_NN_user.txt (the whole
conversation), and answers each with one reply (the DESIGN SPEC + one ```python block), nothing else. It never runs
code, reads the repo or looks at renders, except on a CRITIQUE turn: there it is the app's vision critic and gets
the images the app's critic gets (critique_request.txt lists them) and answers JSON {"pass": .., "issues": [..]}.

The state machine is generate_stream's: a failed build -> the BUILD FAILED feedback (at most MAX_BUILD_REPAIRS,
then the job fails); a built model with check_feedback problems -> the measured-problems feedback (at most
MAX_CHECK_REPAIRS); then up to MAX_CRITIQUE_ROUNDS vision critiques, each failing one -> the review feedback; else
done. WORK/state.json keeps the counters, WORK/final/ the last built job, WORK/log.json the rounds.
"""

from __future__ import annotations

import asyncio
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))

import contextlib  # noqa: E402

with contextlib.redirect_stdout(sys.stderr):            # import-time prints stay off stdout
    from occ_services import studio  # noqa: E402
from occ_services.ai_prompts_v2 import BUILD123D_SYSTEM_PROMPT_V2, REPAIR_PROMPT_V2, user_message_v2  # noqa: E402


def _state(work: Path) -> dict:
    return json.loads((work / "state.json").read_text())


def _save(work: Path, st: dict) -> None:
    (work / "state.json").write_text(json.dumps(st, indent=1))


def _turn(work: Path, st: dict, text: str) -> Path:
    st["turn"] += 1
    p = work / f"turn_{st['turn']:02d}_user.txt"
    p.write_text(text)
    return p


def init(work: Path, prompt: str) -> None:
    work.mkdir(parents=True, exist_ok=True)
    (work / "system_prompt.txt").write_text(BUILD123D_SYSTEM_PROMPT_V2)
    st = {"prompt": prompt, "turn": 0, "build_repairs": 0, "check_repairs": 0, "critiqued": 0, "done": False,
          "code": "", "log": [], "t0": time.time(), "awaiting": "reply"}
    p = _turn(work, st, user_message_v2(prompt))
    _save(work, st)
    print(f"NEXT: answer {p} (system prompt: {work / 'system_prompt.txt'})")


def _finish(work: Path, st: dict, why: str) -> None:
    st["done"] = True
    st["awaiting"] = None
    st["end"] = why
    _save(work, st)
    (work / "log.json").write_text(json.dumps({k: st[k] for k in ("prompt", "log", "end", "build_repairs",
                                                                  "check_repairs", "critiqued")}, indent=1))
    print(f"DONE ({why}). Final model: {work / 'final'}")


def reply(work: Path, response: Path) -> None:
    st = _state(work)
    if st["awaiting"] != "reply":
        sys.exit(f"not expecting a reply now (awaiting {st['awaiting']})")
    text = response.read_text()
    (work / f"turn_{st['turn']:02d}_assistant.md").write_text(text)
    code = studio.extract_code(text) or ""
    if code:
        st["code"] = code
    if not code:
        feedback = "You did not return a ```python code block. Return the complete program."
        st["log"].append({"turn": st["turn"], "kind": "no_code"})
    else:
        job = studio.new_job_id()
        res, _ = asyncio.run(studio.build_and_render(job, code, title=st["prompt"][:60]))
        out = studio.job_dir(job)
        (out / "result.json").write_text(json.dumps(res, default=str))
        st["job"] = job
        ok = bool(res.get("ok"))
        probs = studio.check_feedback(res) if ok else []
        st["log"].append({"turn": st["turn"], "ok": ok, "error": res.get("error"), "problems": probs,
                          "chars": len(text)})
        if ok:
            fin = work / "final"
            shutil.rmtree(fin, ignore_errors=True)
            shutil.copytree(out, fin)
        if not ok:
            st["build_repairs"] += 1
            if st["build_repairs"] > studio.MAX_BUILD_REPAIRS:
                _finish(work, st, f"build failed {st['build_repairs']}x: {res.get('error')}")
                return
            feedback = f"BUILD FAILED\n{res.get('error')}\n{(res.get('traceback') or '')[-2500:]}"
        elif probs and st["check_repairs"] < studio.MAX_CHECK_REPAIRS:
            st["check_repairs"] += 1
            measured = (res.get("spec_report") or {}).get("measured", {})
            feedback = ("The model built, but measuring it found problems:\n- " + "\n- ".join(probs)
                        + f"\n\nMeasured: {json.dumps(measured)}")
        elif studio.VISION_CRITIQUE and st["critiqued"] < studio.MAX_CRITIQUE_ROUNDS:
            st["critiqued"] += 1
            imgs = [str(out / f) for f in ("render.png", "views.png", "drawing.png", "exploded.png") if (out / f).exists()]
            try:
                imgs += [str(p) for p in studio._polish_sheets(job, 4) if p.name.startswith("dwg_")]
            except Exception:
                pass
            req = work / f"critique_{st['critiqued']}_request.txt"
            req.write_text(f"SYSTEM:\n{studio.CRITIC_SYSTEM}\n\nUSER:\nRequest: {st['prompt']}\nRenders of the built "
                           f"model follow.\n" + "\n".join(f"[image] {p}" for p in imgs) + "\n")
            st["awaiting"] = "critique"
            _save(work, st)
            print(f"CRITIQUE: act as the critic in {req} (view each image), then run: critique {work} <json file>")
            return
        else:
            _finish(work, st, "checks clean" if not probs else "check repairs used up")
            return
    p = _turn(work, st, REPAIR_PROMPT_V2.format(feedback=feedback, code=st["code"]))
    _save(work, st)
    print(f"NEXT: answer {p}\n--- feedback ---\n{feedback[:3000]}")


def critique(work: Path, review: Path) -> None:
    st = _state(work)
    if st["awaiting"] != "critique":
        sys.exit("not expecting a critique now")
    import re
    txt = review.read_text()
    m = re.search(r"\{.*\}", txt, re.S)
    try:
        data = json.loads(m.group(0)) if m else {}
    except Exception:
        data = {}
    ok, issues = bool(data.get("pass", True)), [str(i) for i in data.get("issues", [])][:8]
    st["log"].append({"critique": st["critiqued"], "pass": ok, "issues": issues})
    st["awaiting"] = "reply"
    if ok or not issues:
        _finish(work, st, "critic passed")
        return
    feedback = "A design review of the rendered model found:\n- " + "\n- ".join(issues)
    p = _turn(work, st, REPAIR_PROMPT_V2.format(feedback=feedback, code=st["code"]))
    _save(work, st)
    print(f"NEXT: answer {p}")


def main(argv=None) -> int:
    a = list(sys.argv[1:] if argv is None else argv)
    if len(a) != 3 or a[0] not in ("init", "reply", "critique"):
        print(__doc__)
        return 2
    cmd, work = a[0], Path(a[1])
    {"init": lambda: init(work, a[2]), "reply": lambda: reply(work, Path(a[2])),
     "critique": lambda: critique(work, Path(a[2]))}[cmd]()
    return 0


if __name__ == "__main__":
    sys.exit(main())
