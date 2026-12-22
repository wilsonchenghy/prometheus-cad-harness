"""A reference board: photos side by side (in rows), each scaled by HEIGHT only - its true aspect kept. Why: a crop
resized into a fixed box stretched Galaxea R1 Pro 1.6x wide, and a concept drawn from it came out squat (the owner,
Dec 11: "why does your drawing or even the photo look squashed").

    python -m cad_bench.ref_board OUT.jpg IMG [IMG ...] [--height 380] [--per-row 3] [--labels "a,b,c"]"""
import argparse
import sys

from PIL import Image, ImageDraw


def board(paths, out, height=380, per_row=3, labels=None):
    ims = []
    for i, p in enumerate(paths):
        im = Image.open(p).convert("RGB")
        im = im.resize((max(1, round(im.width * height / im.height)), height))   # (height only: the aspect kept)
        if labels and i < len(labels) and labels[i]:
            ImageDraw.Draw(im).text((8, 8), labels[i], fill=(20, 20, 20))
        ims.append(im)
    rows = [ims[k:k + per_row] for k in range(0, len(ims), per_row)]
    w = max(sum(i.width for i in r) for r in rows)
    s = Image.new("RGB", (w, height * len(rows)), "white")
    for r, row in enumerate(rows):
        x = 0
        for im in row:
            s.paste(im, (x, r * height))
            x += im.width
    s.save(out)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("images", nargs="+")
    ap.add_argument("--height", type=int, default=380)
    ap.add_argument("--per-row", type=int, default=3)
    ap.add_argument("--labels", default="")
    a = ap.parse_args(argv)
    print(board(a.images, a.out, a.height, a.per_row, [x.strip() for x in a.labels.split(",")] if a.labels else None))
    return 0


if __name__ == "__main__":
    sys.exit(main())
