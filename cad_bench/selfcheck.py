"""
Pipeline-equivalent feedback for a hand-written (or model-written) program.

    python -m cad_bench.selfcheck path/to/program.py <out_dir>

Builds the program exactly like Studio does and prints what the production
repair loop would feed back to the model: build errors, SPEC mismatches,
disconnected solids, part interference, inverted/invalid solids. Also writes
drawing.png / views.png for visual self-review. It never looks at benchmark
checks or ground truth, so generations produced with it stay comparable to
the product (execution feedback + self-review only).
"""

import asyncio
import json
import sys
from pathlib import Path

from occ_services.studio import build, check_feedback, render_outputs


def main():
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    res = asyncio.run(build(src.read_text(), out))
    if not res.get("ok"):
        print("BUILD FAILED:", res.get("error"))
        print((res.get("traceback") or "")[-2500:])
        sys.exit(1)
    lo, hi = res.get("model_bbox_min"), res.get("model_bbox_max")
    summary = {k: res.get(k) for k in ("model_solid_count", "model_volume", "model_bbox", "model_is_valid", "build_s")}
    summary["parts"] = [p.get("name") if isinstance(p, dict) else p for p in (res.get("parts") or [])]
    print(json.dumps(summary, default=str))
    if lo and hi:
        print("bbox min", lo, "max", hi)
    for j in res.get("joints") or []:
        unit = "mm" if j.get("type") == "slide" else "deg"
        rng = j.get("range") or ["?", "?"]
        state = "clear" if j.get("ok") else f"HIT {j.get('with')} at {j.get('angle')} (clear to {j.get('clear_to')})"
        print(f"joint {j.get('joint')}: swept {rng[0]}..{rng[1]} {unit}: {j.get('error') or state}")
    for m in res.get("motion") or []:
        print(f"MOTION {m.get('param')} = {m.get('value')}: {'clear' if m.get('ok') else m.get('error') or 'collision ' + str(m.get('a')) + '/' + str(m.get('b'))}")
    problems = check_feedback(res)
    print("FEEDBACK:" if problems else "FEEDBACK: none")
    for p in problems:
        print(" -", p)
    render_outputs(out, title=src.stem, parts=res.get("parts"), purchased=res.get("purchased"))
    print("renders:", out / "drawing.png", out / "views.png")


if __name__ == "__main__":
    main()
