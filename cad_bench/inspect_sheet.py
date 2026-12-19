"""The visual inspection sheet: close-ups of every area of a design, rendered in parallel and tiled into one image, to
LOOK at before anyone else does (the owner, Dec 19: "isn't it supposed to be quick inspect, visual check more
accurate and fast" - every miss that day, a gapped frame, a stepped shoulder, bare plates, a shell bolted to nothing,
was visible in a close-up; a geometric pass over 300 bodies took minutes and sees none of the looks).

    python -m cad_bench.inspect_sheet DESIGN.sc [--spots DESIGN.inspect.json] [--jobs 6]

Spots file (beside the design by default): [{"name", "target": [x, y, z], "distance", "yaw", "pitch", "hide": "a,b"}]
- the designer lists every area (each joint, each part's join, the inside with the shells hidden). SolidCraft's shaded
view with edges (sc_shot): edges show seams, steps and gaps better than a studio render. -> DESIGN.inspect.png"""
import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def sheet(design, spots_file=None, jobs=6, size=520) -> Path:
    design = Path(design).resolve()
    sf = Path(spots_file) if spots_file else Path(str(design).rsplit(".sc", 1)[0] + ".inspect.json")
    spots = json.loads(sf.read_text())
    out_dir = Path(str(design) + ".inspect")
    out_dir.mkdir(exist_ok=True)

    def one(sp):
        png = out_dir / f"{sp['name']}.png"
        cmd = [sys.executable, "-m", "cad_bench.sc_shot", str(design), str(png), "--yaw", str(sp.get("yaw", -2.4)),
               "--pitch", str(sp.get("pitch", 0.15)), "--distance", str(sp["distance"]),
               "--target", ",".join(str(v) for v in sp["target"]), "--size", str(size)]
        if sp.get("hide"):
            cmd += ["--hide", sp["hide"]]
        subprocess.run(cmd, cwd=Path(__file__).resolve().parents[1], capture_output=True, timeout=120)
        return png
    with ThreadPoolExecutor(jobs) as ex:
        pngs = list(ex.map(one, spots))
    from PIL import Image, ImageDraw
    cols = 4
    rows = (len(pngs) + cols - 1) // cols
    sh = Image.new("RGB", (cols * size, rows * size), (255, 255, 255))
    for i, (sp, p) in enumerate(zip(spots, pngs)):
        if p.exists():
            sh.paste(Image.open(p).convert("RGB").resize((size, size)), ((i % cols) * size, (i // cols) * size))
        ImageDraw.Draw(sh).text(((i % cols) * size + 8, (i // cols) * size + 6), sp["name"], fill=(200, 40, 0))
    res = Path(str(design).rsplit(".sc", 1)[0] + ".inspect.png")
    sh.save(res)
    return res


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("design")
    a.add_argument("--spots")
    a.add_argument("--jobs", type=int, default=6)
    o = a.parse_args()
    print(sheet(o.design, o.spots, o.jobs))
