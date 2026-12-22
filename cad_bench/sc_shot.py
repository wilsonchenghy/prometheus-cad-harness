"""A still of a design from SolidCraft's own renderer, headless (~2 s): exactly what the app shows - its colours,
edges, real bought parts - not the harness's mesh render (Dec 10, the owner: "screenshot from SolidCraft").

  python -m cad_bench.sc_shot DESIGN.sc OUT.png [--yaw -0.3] [--pitch 0.3] [--distance D] [--target x,y,z]
         [--size 1000] [--views iso,front,right,top] [--set J2="50 deg" ...] [--hide airframe,nose]
         (a sheet; a pose by parameters; parts hidden: a cut-away)

The camera: yaw / pitch in radians; target and distance (mm) default to SolidCraft's own framing of the model.
Rendered as a 2-frame motion export of the first moving joint over 0.01 deg (SolidCraft's headless renderer is the
motion exporter's)."""
import argparse
import os
import shutil
import sys
import tempfile
from pathlib import Path

VIEWS = {"iso": (-0.3, 0.3), "front": (-1.5708, 0.0), "right": (0.0, 0.0), "back": (1.5708, 0.0),
         "left": (3.1416, 0.0), "top": (-1.5708, 1.5)}


def shot(design, out, yaw=-0.3, pitch=0.3, distance=None, target=None, size=1000, joint=None, params=None,
         hide=None, only=None):
    """``hide``: part names (their occurrences, e.g. "airframe,nose") hidden for this still - a cut-away the motion
    exporter keeps (a Section Analysis plane reached it one still late: not offered); the file is not changed"""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "occ_services"))
    import scraft
    D = Path(design).resolve()
    if joint is None:                                # (a moving joint to drive 0.01 deg: the headless renderer is
        js = scraft._daemon_batch(D, params or {}, [{"command": "joint.list", "params": {"moving_only": True,   # the motion
                                                                                  "quiet": True}}])[0]  # exporter's)
        js = (js or {}).get("joints") or [] if isinstance(js, dict) else []
        joint = js[0].get("name") if js else None
    tmp = tempfile.mkdtemp()
    cam = {"yaw": yaw, "pitch": pitch}               # (target / distance left out: SolidCraft frames the model itself)
    if target is not None:
        cam["target"] = list(target)
    if distance is not None:
        cam["distance"] = distance
    p = {"samples": 2, "path": tmp, "width": size, "height": size, "grid": False, "axes": False, "camera": cam}
    if not joint:
        raise SystemExit("sc_shot: the design has no moving joint (SolidCraft's headless renderer is its motion "
                         "exporter): add one, or use the look tier's render")
    v0 = (params or {}).get(joint)                     # (driven from its own value: driven from 0 it reset a posed
    p.update({"joint": joint, "from": v0 if v0 is not None else 0,   #  joint - the Specialist's right finger, Dec 10)
              "to": f"({v0}) + 0.01 deg" if v0 is not None else 0.01})
    pre, post = [], []                                # (the warm server keeps hides between calls: each still puts
    #   back what it hid)
    if hide or only:                                 # (``only``: every other part hidden - one part alone, to judge
        comps = scraft._daemon_batch(D, params or {}, [{"command": "component.list", "params": {"compact": True}}])[0]  # its looks)
        want = {h.strip() for h in (hide or only).split(",") if h.strip()}
        occ = [(c.get("name"), o) for c in comps.get("components", []) for o in c.get("occurrences", [])]
        hit = [o["id"] for n, o in occ if n in want or o.get("name", "").split(":")[0] in want]
        ids = hit if hide else [o["id"] for n, o in occ if o["id"] not in hit]
        if len(hit) < len(want):
            raise SystemExit(f"sc_shot --hide: found {len(ids)} of {sorted(want)}")
        pre.append({"command": "browser.visibility", "params": {"visible": False, "paths": [[i] for i in ids]}})
        post.append({"command": "browser.visibility", "params": {"visible": True, "paths": [[i] for i in ids]}})
    scraft._daemon_batch(D, params or {}, pre + [{"command": "motion.export_animation", "params": p}] + post)
    shutil.move(os.path.join(tmp, "frame-0001.png"), out)
    shutil.rmtree(tmp, ignore_errors=True)
    return out


def main(argv) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("design"); ap.add_argument("out")
    ap.add_argument("--yaw", type=float, default=-0.3); ap.add_argument("--pitch", type=float, default=0.3)
    ap.add_argument("--distance", type=float); ap.add_argument("--target")
    ap.add_argument("--size", type=int, default=1000); ap.add_argument("--views")
    ap.add_argument("--set", action="append", default=[], help="NAME=VALUE: a parameter for this shot (a pose)")
    ap.add_argument("--hide", help="part names hidden for this still: airframe,nose")
    ap.add_argument("--only", help="part names shown alone (every other part hidden)")
    a = ap.parse_args(argv)
    tg = [float(v) for v in a.target.split(",")] if a.target else None
    prm = dict(kv.split("=", 1) for kv in a.set)
    if not a.views:
        print(shot(a.design, a.out, a.yaw, a.pitch, a.distance, tg, a.size, params=prm, hide=a.hide, only=a.only))
        return 0
    from PIL import Image, ImageDraw
    names = a.views.split(",")
    sheet = Image.new("RGB", (a.size * len(names), a.size), "white")
    for i, v in enumerate(names):
        f = shot(a.design, a.out + f".{v}.png", *VIEWS[v], a.distance, tg, a.size, params=prm, hide=a.hide, only=a.only)
        im = Image.open(f).convert("RGB"); ImageDraw.Draw(im).text((8, 8), v, fill=(30, 30, 30))
        sheet.paste(im, (i * a.size, 0)); os.remove(f)
    sheet.save(a.out)
    print(a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
