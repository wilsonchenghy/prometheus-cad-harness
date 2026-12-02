"""
Visual-quality benchmark: proves a change did not make designs look worse.

The check matrix (cad_bench/check_matrix.py) proves the CHECKS did not change; this proves the DESIGNS and their
pictures did not. A fixed set of current designs (quality_bench.json) is built in the look tier (the program with
STUDIO_LOOK=1, no checks), shaded in fixed views, and measured on what makes a part read as made by a professional:

  sharp      share of the exposed outer edge length left raw and sharp (form_check.edge_breaks): the most common
             weakness of the repo's designs (a saw-cut chair 100 %, the owner's leader arm ~26 %)
  sharp_parts  designed parts >= 50 % sharp over >= 60 mm of edge
  ledges     near-flush steps on the outer skin (0.05-1.2 mm): two faces meant to be one
  families   the most unrelated radius families on one part (> 4 reads accidental)
  seams      split faces of one surface (a union left them): lines on the drawing with no edge
  scoops     holes cut into a round
  stacked    plates of two parts a hairline (0.5-3 mm) apart: read as one doubled plate
  boxes      parts that are a bare rectangular block: on a bought part a stand-in for the real model

and a FORM SCORE 0-100 from those (the formula is ``score()``: transparent on purpose, it is for comparing runs, not
an absolute grade). The images are compared view by view against the baseline (SSIM): a speed change that alters
geometry, tessellation or the shading shows up as CHANGED with a side-by-side sheet to look at.

    python -m cad_bench.quality_bench run OUT_DIR [--only a,b] [--jobs 2]     build, measure, render (~4 min, 2 jobs)
    python -m cad_bench.quality_bench compare BASE_DIR NEW_DIR [--strict]   exit 1 = a design got worse
    python -m cad_bench.quality_bench vision OUT_DIR                        rubric grades by a vision model
                                                                           (needs ANTHROPIC_API_KEY; optional)
    python -m cad_bench.quality_bench show OUT_DIR
    (--config other.json: another design list in quality_bench.json's format)

The committed baseline is cad_bench/results/quality_bench_baseline/ (summary.json + the views). A change that is
meant to improve looks commits a new baseline with it; any other change must compare clean against it:
WORSE = the form score fell by >= 1 point, or a design stopped building; CHANGED = a view differs (SSIM < 0.985):
read compare_<design>.png (base above, new below) and say in the commit why it changed (--strict fails on it).

The rubric the vision grader (and a human reviewer) scores against is RUBRIC below: the same bar as the critic,
"from the first glance, made by a professional engineer with decades of experience".
"""

from __future__ import annotations

import concurrent.futures as cf
import contextlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]                  # the repository root
CONFIG = Path(__file__).with_suffix(".json")
BASELINE = ROOT / "cad_bench" / "results" / "quality_bench_baseline"
SKIP_PROCESS = ("sheet", "laser", "pcb", "film", "fabric", "cable")   # edges sharp by nature: not judged
SSIM_CHANGED = 0.985
SCORE_DROP = 1.0

RUBRIC = """Grade this CAD design as a senior design engineer with decades of experience would at first glance. Score each criterion 1-5 (5 = what a professional product team ships, 3 = competent but amateur tells, 1 = reads as primitives / a placeholder):
- proportions: overall proportions and the balance of masses; main members sized for their loads, nothing spindly or bloated
- edges: outside edges broken (fillets / chamfers) consistently; no raw saw-cut boxes; one small family of radii
- features: walls, bosses, ribs, holes and fasteners sized and placed like a real part (counterbores, standard screws, ribs where loads go)
- splits: sensible part splits and joints; parts look assembled and held, not floating or stuck together
- surfaces: continuous surfaces, no near-flush steps, seams, doubled plates or lumps; transitions blended
- realism: bought parts (motors, boards, batteries, connectors) look like the real ones, not boxes; it looks manufacturable
- finish: colour and material choice reads as a deliberate product palette, not default or toy colours
Then "overall" 1-10 and the three most valuable fixes. Reply with JSON only:
{"proportions": n, "edges": n, "features": n, "splits": n, "surfaces": n, "realism": n, "finish": n, "overall": n, "fixes": ["...", "...", "..."]}"""


def _designs(only=None):
    cfg = json.loads(Path(os.environ.get("QUALITY_BENCH_CONFIG") or CONFIG).read_text())
    ds = [d for d in cfg["designs"] if not only or d["name"] in only]
    return cfg, ds


# ---------------------------------------------------------------------------------------------------------------------
# one design (runs in its own process: a program's globals and OCC memory stay out of the others)
# ---------------------------------------------------------------------------------------------------------------------

def _measure(ns) -> dict:
    sys.path.insert(0, str(ROOT / "occ_services"))
    import form_check as fc
    parts0 = [(str(n), s) for n, s in (ns.get("parts") or {"result": ns.get("result")}).items() if s is not None]
    try:                                         # catalogue parts (boards.board(...)) are bought, as the runner counts them
        from boards import apply_catalogue
        apply_catalogue(ns, parts0)
    except Exception:
        pass
    bought = set(str(x) for x in (ns.get("PURCHASED") or []))
    proc = ns.get("PROCESS") or {}
    parts = [(str(n), s) for n, s in (ns.get("parts") or {"result": ns.get("result")}).items() if s is not None]
    designed = [(n, s) for n, s in parts if n not in bought
                and not str(proc.get(n, "print") if isinstance(proc, dict) else proc).startswith(SKIP_PROCESS)]
    per, sharp_mm, outer_mm = {}, 0.0, 0.0
    boxes = {}
    m = {"ledges": 0, "families": 0, "seams": 0, "scoops": 0}
    for n, s in designed:
        row = {}
        try:
            eb = fc.edge_breaks(s, neighbours=fc._touching_parts(n, s, parts, boxes=boxes))   # mating edges: not counted
            row["sharp"] = eb["share"]
            row["sharp_mm"], row["outer_mm"] = eb["sharp_mm"], eb["outer_mm"]
            if eb["share"] is not None:
                sharp_mm += eb["sharp_mm"]
                outer_mm += eb["outer_mm"]
        except Exception as e:
            row["error"] = f"edge_breaks: {e}"
        try:
            nf = len(s.faces())
            row["families"] = fc.families(fc.radii(s))
            row["seams"] = len(fc.seam_lines(s))
            row["scoops"] = len(fc.hole_scoops(s))
            row["ledges"] = len(fc.ledges(s)) if nf <= 800 else None     # pairwise on planes: skip very large parts
            for k in m:
                v = row.get(k) or 0
                m[k] = max(m[k], v) if k == "families" else m[k] + v
        except Exception as e:
            row["error"] = (row.get("error", "") + f" form: {e}").strip()
        per[n] = row
    try:
        stacked = len(fc.stacked_faces(parts, skip=list(bought)))
    except Exception:
        stacked = None
    boxes_bought = [n for n, s in parts if n in bought and fc.bare_box(s)]
    boxes_designed = [n for n, s in designed if fc.bare_box(s)]
    sharp_parts = [n for n, r in per.items() if (r.get("sharp") or 0) >= fc.SHARP_SHARE
                   and (r.get("sharp_mm") or 0) >= fc.SHARP_MIN_MM]
    return {"n_parts": len(parts), "n_designed": len(designed),
            "sharp": round(sharp_mm / outer_mm, 3) if outer_mm else 0.0, "sharp_parts": sharp_parts, **m,
            "stacked": stacked, "boxes": boxes_bought + boxes_designed, "per_part": per}


def score(m: dict) -> float:
    """The form score, 0-100: 100 less the penalties (each capped so one kind of fault cannot hide the rest)."""
    p = 45.0 * (m.get("sharp") or 0.0)
    p += 2.0 * min(len(m.get("sharp_parts") or []), 5)
    p += 3.0 * min(m.get("ledges") or 0, 5)
    p += 3.0 * max(0, min((m.get("families") or 0) - 4, 4))
    p += 1.0 * min(m.get("seams") or 0, 8)
    p += 2.0 * min(m.get("scoops") or 0, 5)
    p += 3.0 * min(m.get("stacked") or 0, 5)
    p += 3.0 * min(len(m.get("boxes") or []), 5)
    return round(max(0.0, 100.0 - p), 1)


def one(prog: str, out: str, views, size: int, hide=()) -> dict:
    import runpy
    import numpy as np
    from PIL import Image
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)
    os.environ["STUDIO_LOOK"] = "1"
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "occ_services"))
    sys.path.insert(0, str((ROOT / prog).resolve().parent))
    t0 = time.time()
    r = {"prog": prog, "ok": False}
    try:
        with contextlib.redirect_stdout(sys.stderr):
            ns = runpy.run_path(str(ROOT / prog), run_name="__main__")
    except Exception:
        import traceback
        r["error"] = traceback.format_exc()[-1500:]
        return r
    r["t_program"] = round(time.time() - t0, 1)
    t1 = time.time()
    r.update(_measure(ns))
    r["score"] = score(r)
    r["t_measure"] = round(time.time() - t1, 1)
    t2 = time.time()
    from cad_bench.agent_build import LOOK_DIRS
    import subd
    colors = ns.get("COLORS") or ns.get("colors") or {}

    def hexrgb(h):
        if isinstance(h, str) and h.startswith("#") and len(h) in (4, 7):
            h = h if len(h) == 7 else "#" + "".join(c * 2 for c in h[1:])
            return tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5))
        return (0.62, 0.64, 0.68)
    items = [(s, hexrgb(colors.get(n))) for n, s in (ns.get("parts") or {"result": ns.get("result")}).items()
             if s is not None and n not in hide]                         # hide: a shell that covers what is judged
    ims = []
    with contextlib.redirect_stdout(sys.stderr):
        for v in views:
            im = Image.fromarray((np.clip(subd.look(items, direction=LOOK_DIRS[v], size=size), 0, 1) * 255).astype(np.uint8))
            im.save(out_p / f"view_{v}.png")
            ims.append(im)
    sheet = Image.new("RGB", (sum(i.width for i in ims), size), (215, 219, 224))
    x = 0
    for i in ims:
        sheet.paste(i.convert("RGB"), (x, 0))
        x += i.width
    sheet.save(out_p / "look.png")
    r["t_render"] = round(time.time() - t2, 1)
    r["ok"] = True
    return r


# ---------------------------------------------------------------------------------------------------------------------
# run / compare / show
# ---------------------------------------------------------------------------------------------------------------------

def _run_one(d, out: Path, views, size) -> dict:
    t0 = time.time()
    cmd = [sys.executable, "-m", "cad_bench.quality_bench", "_one", d["prog"], str(out / d["name"]), ",".join(views), str(size),
           ",".join(d.get("hide") or [])]
    try:
        p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, timeout=900)
        line = [x for x in p.stdout.splitlines() if x.startswith("{")]
        r = json.loads(line[-1]) if line else {"ok": False, "error": (p.stderr or "")[-1500:]}
    except subprocess.TimeoutExpired:
        r = {"ok": False, "error": "timed out (900 s)"}
    r["wall_s"] = round(time.time() - t0, 1)
    r["kind"] = d.get("kind")
    return r


def run(out: str, only=None, jobs: int = 2) -> dict:
    cfg, ds = _designs(only)
    out_p = Path(out)
    out_p.mkdir(parents=True, exist_ok=True)
    views, size = cfg["views"], cfg["size"]
    res = {"views": views, "size": size, "time": time.strftime("%Y-%m-%d %H:%M"), "designs": {}}
    with cf.ThreadPoolExecutor(max(1, jobs)) as ex:
        futs = {ex.submit(_run_one, d, out_p, views, size): d["name"] for d in ds}
        for f in cf.as_completed(futs):
            res["designs"][futs[f]] = f.result()
            print(f"  {futs[f]}: {'ok' if f.result().get('ok') else 'FAILED'} {f.result().get('wall_s')} s", file=sys.stderr)
    res["designs"] = {d["name"]: res["designs"][d["name"]] for d in ds}
    prev = out_p / "summary.json"
    if only and prev.exists():                                  # a partial run updates its rows in an existing summary
        old = json.loads(prev.read_text())
        old["designs"].update(res["designs"])
        res = old
    prev.write_text(json.dumps(res, indent=1))
    _contact_sheet(out_p, res)
    return res


def _contact_sheet(out_p: Path, res: dict) -> None:
    from PIL import Image, ImageDraw
    rows = [(n, r) for n, r in res["designs"].items() if r.get("ok") and (out_p / n / "look.png").exists()]
    if not rows:
        return
    ims = [Image.open(out_p / n / "look.png").convert("RGB") for n, _ in rows]
    W = max(i.width for i in ims)
    sheet = Image.new("RGB", (W, sum(i.height + 22 for i in ims)), "white")
    d, y = ImageDraw.Draw(sheet), 0
    for (n, r), im in zip(rows, ims):
        d.text((6, y + 5), f"{n}   form score {r['score']}   sharp {r['sharp']:.0%}   sharp parts {len(r['sharp_parts'])}   "
                           f"ledges {r['ledges']}   families {r['families']}   seams {r['seams']}   stacked {r['stacked']}   "
                           f"boxes {len(r['boxes'])}" + (f"   vision {r['vision']['overall']}/10" if r.get("vision") else ""),
               fill="black")
        sheet.paste(im, (0, y + 22))
        y += im.height + 22
    sheet.save(out_p / "contact_sheet.png")


def show(res: dict) -> str:
    ls = [f"{'design':20s} {'ok':3s} {'score':>6s} {'sharp':>6s} {'sh.parts':>8s} {'ledges':>6s} {'fam':>4s} {'seams':>5s} "
          f"{'scoops':>6s} {'stack':>5s} {'boxes':>5s} {'vision':>6s} {'wall_s':>7s}"]
    for n, r in res["designs"].items():
        if not r.get("ok"):
            ls.append(f"{n:20s} NO   {str(r.get('error'))[-90:]}")
            continue
        v = (r.get("vision") or {}).get("overall")
        ls.append(f"{n:20s} y   {r['score']:6.1f} {r['sharp']:6.0%} {len(r['sharp_parts']):8d} {r['ledges']:6d} {r['families']:4d} "
                  f"{r['seams']:5d} {r['scoops']:6d} {str(r['stacked']):>5s} {len(r['boxes']):5d} {str(v or '-'):>6s} "
                  f"{r.get('wall_s', 0):7.1f}")
    ok = [r for r in res["designs"].values() if r.get("ok")]
    if ok:
        ls.append(f"{'MEAN':20s}     {sum(r['score'] for r in ok) / len(ok):6.1f} {sum(r['sharp'] for r in ok) / len(ok):6.0%}")
    return "\n".join(ls)


def _ssim(a, b) -> float:
    """Mean SSIM of two images (grey, 7 px windows); 1.0 = the same picture."""
    import numpy as np
    from scipy.ndimage import uniform_filter
    x = np.asarray(a.convert("L"), dtype=np.float64)
    y = np.asarray(b.convert("L").resize(a.size), dtype=np.float64)
    c1, c2 = (0.01 * 255) ** 2, (0.03 * 255) ** 2
    mx, my = uniform_filter(x, 7), uniform_filter(y, 7)
    vx, vy = uniform_filter(x * x, 7) - mx * mx, uniform_filter(y * y, 7) - my * my
    cxy = uniform_filter(x * y, 7) - mx * my
    s = ((2 * mx * my + c1) * (2 * cxy + c2)) / ((mx * mx + my * my + c1) * (vx + vy + c2))
    return float(s.mean())


def compare(base: str, new: str, strict: bool = False) -> tuple:
    from PIL import Image, ImageDraw
    bp, np_ = Path(base), Path(new)
    a, b = json.loads((bp / "summary.json").read_text()), json.loads((np_ / "summary.json").read_text())
    lines, worse, changed = [], False, False
    for n, rb in b["designs"].items():
        ra = a["designs"].get(n)
        if ra is None:
            lines.append(f"{n}: new design (no baseline)")
            continue
        if ra.get("ok") and not rb.get("ok"):
            lines.append(f"{n}: WORSE: stopped building: {str(rb.get('error'))[-200:]}")
            worse = True
            continue
        if not (ra.get("ok") and rb.get("ok")):
            lines.append(f"{n}: base ok={ra.get('ok')} new ok={rb.get('ok')}")
            continue
        d = round(rb["score"] - ra["score"], 1)
        bits = []
        for k in ("sharp", "ledges", "families", "seams", "scoops", "stacked"):
            if ra.get(k) != rb.get(k):
                bits.append(f"{k} {ra.get(k)} -> {rb.get(k)}")
        for k in ("sharp_parts", "boxes"):
            if sorted(ra.get(k) or []) != sorted(rb.get(k) or []):
                bits.append(f"{k} {len(ra.get(k) or [])} -> {len(rb.get(k) or [])}")
        sims = {}
        for v in b.get("views", []):
            fa, fb = bp / n / f"view_{v}.png", np_ / n / f"view_{v}.png"
            if fa.exists() and fb.exists():
                sims[v] = round(_ssim(Image.open(fa), Image.open(fb)), 4)
        low = {v: s for v, s in sims.items() if s < SSIM_CHANGED}
        tag = "WORSE" if d <= -SCORE_DROP else ("better" if d >= SCORE_DROP else "same score")
        worse |= d <= -SCORE_DROP
        if low:
            changed = True
            la, lb = Image.open(bp / n / "look.png").convert("RGB"), Image.open(np_ / n / "look.png").convert("RGB")
            sh = Image.new("RGB", (max(la.width, lb.width), la.height + lb.height + 20), "white")
            sh.paste(la, (0, 0))
            sh.paste(lb, (0, la.height + 20))
            ImageDraw.Draw(sh).text((6, la.height + 4), f"above: {base}   below: {new}", fill="black")
            sh.save(np_ / f"compare_{n}.png")
        lines.append(f"{n}: {tag} ({ra['score']} -> {rb['score']})" + (f"; {', '.join(bits)}" if bits else "")
                     + (f"; CHANGED views {low}: look at {np_ / f'compare_{n}.png'}" if low else ""))
        ta, tb = ra.get("wall_s") or 0, rb.get("wall_s") or 0
        if ta and tb and abs(tb - ta) > max(5.0, 0.25 * ta):
            lines.append(f"{n}: time {ta:g} s -> {tb:g} s")
    return lines, worse or (strict and changed)


# ---------------------------------------------------------------------------------------------------------------------
# vision grades (optional)
# ---------------------------------------------------------------------------------------------------------------------

def vision(out: str, only=None) -> dict:
    import base64
    from anthropic import Anthropic
    if not os.getenv("ANTHROPIC_API_KEY"):
        raise SystemExit("vision grading needs ANTHROPIC_API_KEY (the geometric metrics and the views need nothing)")
    client = Anthropic()
    model = os.getenv("QUALITY_BENCH_MODEL") or os.getenv("ANTHROPIC_MODEL_NAME") or "claude-opus-5-5"
    out_p = Path(out)
    res = json.loads((out_p / "summary.json").read_text())
    import re
    for n, r in res["designs"].items():
        if not r.get("ok") or (only and n not in only):
            continue
        img = base64.b64encode((out_p / n / "look.png").read_bytes()).decode()
        msg = client.messages.create(model=model, max_tokens=800, messages=[{"role": "user", "content": [
            {"type": "text", "text": f"Design: {n} ({r.get('kind')}). Views: {', '.join(res['views'])}."},
            {"type": "image", "source": {"type": "base64", "media_type": "image/png", "data": img}},
            {"type": "text", "text": RUBRIC}]}])
        text = "".join(getattr(b_, "text", "") for b_ in msg.content)
        mm = re.search(r"\{.*\}", text, re.S)
        try:
            r["vision"] = json.loads(mm.group(0)) if mm else {"raw": text[:400]}
        except Exception:
            r["vision"] = {"raw": text[:400]}
        r["vision"]["model"] = model
        print(f"  {n}: {r['vision'].get('overall')}/10", file=sys.stderr)
    (out_p / "summary.json").write_text(json.dumps(res, indent=1))
    _contact_sheet(out_p, res)
    return res


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = lambda k, d=None: next((sys.argv[i + 1] for i, x in enumerate(sys.argv) if x == f"--{k}" and i + 1 < len(sys.argv)), d)
    a = [x for x in a if x not in (opt("only"), opt("jobs"), opt("config"))]
    only = (opt("only") or "").split(",") if opt("only") else None
    if opt("config"):                                          # another design list (same format as quality_bench.json)
        os.environ["QUALITY_BENCH_CONFIG"] = str(Path(opt("config")).resolve())
    if a and a[0] == "_one":
        print(json.dumps(one(a[1], a[2], a[3].split(","), int(a[4]), [h for h in (a[5] if len(a) > 5 else "").split(",") if h]),
                         default=str))
    elif a and a[0] == "run":
        print(show(run(a[1], only=only, jobs=int(opt("jobs", "2")))))
        print(f"contact sheet: {Path(a[1]) / 'contact_sheet.png'}")
    elif a and a[0] == "compare":
        ls, bad = compare(a[1], a[2], strict="--strict" in sys.argv)
        print("\n".join(ls) + ("\nWORSE on at least one design" if bad else "\nno design got worse"))
        sys.exit(1 if bad else 0)
    elif a and a[0] == "vision":
        print(show(vision(a[1], only=only)))
    elif a and a[0] == "show":
        print(show(json.loads((Path(a[1]) / "summary.json").read_text())))
    else:
        print(__doc__)
        sys.exit(2)
