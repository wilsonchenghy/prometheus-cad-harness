"""
Showcase video: a design's renders and its simulation cut together, motion only (no title cards, no captions: the
owner's taste). Segments come from a JSON list; each fades in / out to white:

    python -m cad_bench.showcase segments.json out.mp4 [--fps 24] [--size 1280x720]

    [{"frames": "tt/f*.png", "fade_in": 0.8},                         # a pbr_render --orbit turntable or move
     {"frames": "poses/f*.png", "slow": 2, "hold": 1.0},              # a --poses sequence, played at half speed
     {"crossfade": ["solid/f*.png", "ghost/f*.png"], "hold": 0.8},    # two passes of one move (see below)
     {"still": "layers.png", "secs": 5, "zoom": [1.0, 1.9], "to": [0.36, 0.78], "bg": "#16181c"},   # a slow push-in
     {"clip": "walk.mp4", "inset": true}]                             # demo.run's video: chase full frame + inset

A move into a design (the shell going see-through on the way in) is two pbr_render passes of the same camera path:
``--orbit N --dir-to ... --dolly 0.5 --look-to x,y,z`` once solid with ``--frames 0,k1`` and once with
``--ghost shell,lid --frames k0,N-1`` (k0 < k1); "crossfade" blends them over the frames both have. Path-traced
frames are denoised (ffmpeg nlmeans) as they are encoded. Check a cut on stills before the long renders (the
owner's rule): render a move's first, middle and last frame at low spp with --frames.
"""
from __future__ import annotations

import argparse
import glob
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

FPS = 24
W, H = 1280, 720


def _ease(t):
    return t * t * (3 - 2 * t)


def _numbered(pattern):
    """{frame number: path} for a glob of numbered frames (f000.png ...)"""
    out = {}
    for p in glob.glob(pattern):
        m = re.findall(r"(\d+)", Path(p).stem)
        if m:
            out[int(m[-1])] = p
    return out


def _load(p):
    im = Image.open(p).convert("RGB")
    return im if im.size == (W, H) else im.resize((W, H), Image.LANCZOS)


def _fit(img, bg):
    img = img.convert("RGB")
    s = min(W / img.width, H / img.height)
    im = img.resize((int(img.width * s), int(img.height * s)), Image.LANCZOS)
    out = Image.new("RGB", (W, H), bg)
    out.paste(im, ((W - im.width) // 2, (H - im.height) // 2))
    return out


def seg_frames(spec):
    """a frame sequence; "slow": n shows it n times slower, blending each frame into the next (a pose sequence
    rendered at a few frames a second plays smoothly); "hold": seconds on the last frame"""
    fr = _numbered(spec["frames"])
    slow = max(1, int(spec.get("slow", 1)))
    keys = sorted(fr)
    last = None
    for i, k in enumerate(keys):
        f = _load(fr[k])
        nxt = _load(fr[keys[i + 1]]) if slow > 1 and i + 1 < len(keys) else None
        for j in range(slow if nxt is not None else 1):
            yield f if j == 0 else Image.blend(f, nxt, j / slow)
        last = f
    for _ in range(int(spec.get("hold", 0.0) * FPS)):
        yield last


def seg_crossfade(spec):
    a, b = (_numbered(p) for p in spec["crossfade"])
    both = sorted(set(a) & set(b))
    k0, k1 = (both[0], both[-1]) if both else (None, None)
    last = None
    for k in sorted(set(a) | set(b)):
        if k in a and k in b:
            t = _ease((k - k0) / max(1, k1 - k0))
            f = Image.blend(_load(a[k]), _load(b[k]), t)
        else:
            f = _load(a[k] if k in a else b[k])
        last = f
        yield f
    for _ in range(int(spec.get("hold", 0.0) * FPS)):
        yield last


def seg_still(spec):
    img = _fit(Image.open(spec["still"]), spec.get("bg", "#f6f7f9"))
    big = img.resize((W * 2, H * 2), Image.LANCZOS)
    z0, z1 = spec.get("zoom", [1.0, 1.15])
    c0, c1 = spec.get("from", [0.5, 0.5]), spec.get("to", [0.5, 0.5])
    n = int(spec.get("secs", 4.0) * FPS)
    for k in range(n):
        t = _ease(k / max(1, n - 1))
        z = z0 + (z1 - z0) * t
        cx, cy = (c0[0] + (c1[0] - c0[0]) * t) * big.width, (c0[1] + (c1[1] - c0[1]) * t) * big.height
        w, h = big.width / z, big.height / z
        x0, y0 = min(max(cx - w / 2, 0), big.width - w), min(max(cy - h / 2, 0), big.height - h)
        yield big.crop((int(x0), int(y0), int(x0 + w), int(y0 + h))).resize((W, H), Image.LANCZOS)


def _faded(frames, fin, fout, color=(255, 255, 255)):
    frames = list(frames)
    n, a, b = len(frames), int(fin * FPS), int(fout * FPS)
    bg = np.array(color, float)
    for k, f in enumerate(frames):
        al = min(1.0, (k + 1) / a if a else 1.0, (n - k) / b if b else 1.0)
        yield f if al >= 1.0 else Image.fromarray((np.asarray(f, float) * al + bg * (1 - al)).astype(np.uint8))


def _encode(frames, path, denoise):
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
           "-r", str(FPS), "-i", "-"] + (["-vf", "nlmeans=s=1.8:p=5:r=9"] if denoise else []) + \
          ["-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", "-preset", "slow", str(path)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for f in frames:
        p.stdin.write(np.asarray(f).tobytes())
    p.stdin.close()
    p.wait()


def _clip(spec, path):
    src = spec["clip"]
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", src],
                               capture_output=True, text=True).stdout.strip())
    fin, fout = spec.get("fade_in", 0.5), spec.get("fade_out", 1.2)
    if spec.get("inset", True):          # demo.run's frame: chase | top (or dock close-up), side by side
        fc = (f"[0:v]split[a][b];[a]crop=iw/2:ih:0:0,scale={W}:{H}[m];[b]crop=iw/2:ih:iw/2:0,scale=400:225,"
              f"pad=408:233:4:4:white[p];[m][p]overlay=W-w-28:28,")
    else:
        fc = f"[0:v]scale={W}:{H},"
    fc += (f"fps={FPS},fade=t=in:st=0:d={fin}:color=white,"
           f"fade=t=out:st={max(0.0, dur - fout)}:d={fout}:color=white[out]")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", src, "-filter_complex", fc, "-map", "[out]", "-an",
                    "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", "20", str(path)], check=True)


def build(segments, out, tmp=None):
    tmp = Path(tmp or tempfile.mkdtemp(prefix="showcase_"))
    parts = []
    for i, spec in enumerate(segments):
        p = tmp / f"seg_{i:02d}.mp4"
        if "clip" in spec:
            _clip(spec, p)
        else:
            kind = "frames" if "frames" in spec else "crossfade" if "crossfade" in spec else "still"
            gen = {"frames": seg_frames, "crossfade": seg_crossfade, "still": seg_still}[kind](spec)
            _encode(_faded(gen, spec.get("fade_in", 0.35), spec.get("fade_out", 0.35)), p,
                    denoise=spec.get("denoise", kind != "still"))
        parts.append(p)
        print("segment", i, list(spec)[0], flush=True)
    lst = tmp / "list.txt"
    lst.write_text("".join(f"file '{p}'\n" for p in parts))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(lst), "-c", "copy",
                    str(out)], check=True)
    return out


def main(argv=None) -> int:
    global FPS, W, H
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("segments", help="JSON list of segments")
    ap.add_argument("out")
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--size", default="1280x720")
    a = ap.parse_args(argv)
    FPS = a.fps
    W, H = (int(v) for v in a.size.split("x"))
    print(build(json.loads(Path(a.segments).read_text()), a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
