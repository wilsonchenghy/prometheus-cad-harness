"""The visual inspection sheet: close-ups of every area of a design, rendered in parallel and tiled into one image, to
LOOK at before anyone else does (the owner, Dec 19: "isn't it supposed to be quick inspect, visual check more
accurate and fast" - every miss that day, a gapped frame, a stepped shoulder, bare plates, a shell bolted to nothing,
was visible in a close-up; a geometric pass over 300 bodies took minutes and sees none of the looks).

    python -m cad_bench.inspect_sheet DESIGN.sc [--spots DESIGN.inspect.json] [--jobs 6]

Spots file (beside the design by default): [{"name", "target": [x, y, z], "distance", "yaw", "pitch", "hide": "a,b"}]
- the designer lists every area (each joint, each part's join, the inside with the shells hidden). SolidCraft's shaded
view with edges (sc_shot): edges show seams, steps and gaps better than a studio render. -> DESIGN.inspect.png

    python -m cad_bench.inspect_sheet DESIGN.sc --parts      -> DESIGN.parts.png
every part ALONE (the rest hidden), front and back: a part is judged by its own looks one by one, not lost in the
whole robot (the owner, Dec 20: "inspect piece one by one ... just overall look seems stupid"). Right-hand copies of
an L_ part are left out (mirrors)."""
import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def part_spots(design):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
    import scraft
    cs = scraft._daemon_batch(design, {}, [{"command": "component.list", "params": {"compact": True}}])[0]
    names = [c["name"] for c in cs.get("components", []) if c.get("occurrences")]
    names = [n for n in names if not (n.startswith("R_") and "L_" + n[2:] in names)]
    return [{"name": f"{n} {v}", "only": n, "yaw": y, "pitch": 0.3} for n in names
            for v, y in (("front", -2.4), ("back", 0.75))]


def sheet(design, spots_file=None, jobs=6, size=520, parts=False) -> Path:
    design = Path(design).resolve()
    sf = Path(spots_file) if spots_file else Path(str(design).rsplit(".sc", 1)[0] + ".inspect.json")
    spots = part_spots(design) if parts else json.loads(sf.read_text())
    size = 360 if parts else size
    out_dir = Path(str(design) + (".parts" if parts else ".inspect"))
    out_dir.mkdir(exist_ok=True)

    def one(sp):
        png = out_dir / f"{sp['name']}.png"
        cmd = [sys.executable, "-m", "cad_bench.sc_shot", str(design), str(png), "--yaw", str(sp.get("yaw", -2.4)),
               "--pitch", str(sp.get("pitch", 0.15)), "--size", str(size)]
        if sp.get("target"):
            cmd += ["--distance", str(sp["distance"]), "--target", ",".join(str(v) for v in sp["target"])]
        if sp.get("only"):
            cmd += ["--only", sp["only"]]
        if sp.get("hide"):
            cmd += ["--hide", sp["hide"]]
        subprocess.run(cmd, cwd=Path(__file__).resolve().parents[1], capture_output=True, timeout=120)
        return png
    with ThreadPoolExecutor(jobs) as ex:
        pngs = list(ex.map(one, spots))
    from PIL import Image, ImageDraw
    cols = 8 if parts else 4
    rows = (len(pngs) + cols - 1) // cols
    sh = Image.new("RGB", (cols * size, rows * size), (255, 255, 255))
    for i, (sp, p) in enumerate(zip(spots, pngs)):
        if p.exists():
            sh.paste(Image.open(p).convert("RGB").resize((size, size)), ((i % cols) * size, (i // cols) * size))
        ImageDraw.Draw(sh).text(((i % cols) * size + 8, (i // cols) * size + 6), sp["name"], fill=(200, 40, 0))
    res = Path(str(design).rsplit(".sc", 1)[0] + (".parts.png" if parts else ".inspect.png"))
    sh.save(res)
    return res


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("design")
    a.add_argument("--spots")
    a.add_argument("--jobs", type=int, default=6)
    a.add_argument("--parts", action="store_true", help="every part alone, front and back")
    o = a.parse_args()
    print(sheet(o.design, o.spots, o.jobs, parts=o.parts))
