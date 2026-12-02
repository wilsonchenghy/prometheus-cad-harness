"""Gaps in a plated shell, seen from outside: rays from an axis (a torso's, a limb's) or a point (a helmet's), the
first outer plate each meets; a ray that meets none (or meets the wearer, a liner, a mechanism first) inside the shell's
extent sees a gap. The map shows each gap by width (mm across), so a panel line (the design's 2-3 mm reveal) and a hole
read apart.

    python -m cad_bench.gap_audit prog.py out.png [--axis=x,y,z0,z1 | --point=x,y,z] [--skip=liner,wearer,...]
           [--wide=4] [--set NAME=value]

(Oct 16, the owner: "so many random gaps - surface model and merge them". Found on the helmet: design reveals 2-10 mm
measured from a download, ragged cuts where moving plates met the shell; iron_mk/close_gaps.py closes a table's.)
"""
import argparse
import math
import os
import sys

import numpy as np


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("prog")
    ap.add_argument("out")
    ap.add_argument("--axis", default="")
    ap.add_argument("--point", default="")
    ap.add_argument("--skip", default="liner,wearer,servo,bracket,knuckle,pin,horn,link,lever,flap_tab,motor,worm,wheel,shaft,hub")
    ap.add_argument("--wide", type=float, default=4.0, help="mm: gaps wider than this are listed as holes")
    ap.add_argument("--step", type=float, default=1.0, help="deg (around) / mm (along the axis)")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args(argv)
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:0] = [os.path.join(here, "..", "occ_services"), os.path.join(here, "..")]
    from cad_bench import wearfit
    from posing import run_posed
    import trimesh
    from scipy.ndimage import binary_closing, binary_fill_holes, label, distance_transform_edt
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sets = {k: float(v) for k, v in (s.split("=") for s in a.set)}
    sys.path.insert(0, os.path.dirname(os.path.abspath(a.prog)))
    ns = run_posed(os.path.abspath(a.prog), sets)
    P = ns["parts"]
    skip = tuple(s for s in a.skip.split(",") if s)
    names = [n for n in P if not any(k in n for k in skip)]
    meshes = []
    owner = []
    for i, n in enumerate(names):
        m = wearfit._mesh(P[n])
        if m is None:
            continue
        meshes.append(m)
        owner.append(np.full(len(m.faces), i))
    M = trimesh.util.concatenate(meshes)
    own = np.concatenate(owner)
    if a.axis:
        x, y, z0, z1 = (float(v) for v in a.axis.split(","))
        th = np.radians(np.arange(-180.0, 180.0, a.step))
        zs = np.arange(z0, z1, a.step)
        TH, Z = np.meshgrid(th, zs)
        o = np.c_[np.full(TH.size, x), np.full(TH.size, y), Z.ravel()]
        dv = np.c_[np.cos(TH).ravel(), np.sin(TH).ravel(), np.zeros(TH.size)]
        shape = TH.shape
        ext = (-180, 180, z0, z1)
        ylab = "z (mm)"
    else:
        c = np.array([float(v) for v in a.point.split(",")])
        az, el = np.radians(np.arange(-180.0, 180.0, a.step)), np.radians(np.arange(-80.0, 89.0, a.step))
        AZ, EL = np.meshgrid(az, el)
        dv = np.c_[np.cos(EL).ravel() * np.cos(AZ).ravel(), np.cos(EL).ravel() * np.sin(AZ).ravel(), np.sin(EL).ravel()]
        o = np.repeat(c[None], len(dv), 0)
        shape = AZ.shape
        ext = (-180, 180, -80, 89)
        ylab = "elevation (deg)"
    far = np.full(len(dv), -1.0)
    who = np.full(len(dv), -1)
    for c0 in range(0, len(dv), 20000):                 # (in batches: all at once ran out of memory, 16 GB)
        sl = slice(c0, c0 + 20000)
        locs, ri, ti = M.ray.intersects_location(o[sl], dv[sl], multiple_hits=True)
        if not len(ri):
            continue
        dist = np.linalg.norm(locs - o[sl][ri], axis=1)
        for k in np.argsort(dist):                      # the outermost hit along each ray (the skin seen from outside)
            far[c0 + ri[k]] = dist[k]
            who[c0 + ri[k]] = own[ti[k]]
    cov = (who >= 0).reshape(shape)
    extent = binary_fill_holes(binary_closing(cov, iterations=6))
    gap = extent & ~cov
    r_med = float(np.median(far[far > 0]))
    px = math.radians(a.step) * r_med                # (mm a step around spans at the shell)
    sampling = (a.step, px) if a.axis else (px, px)   # (rows: along the axis in mm / elevation; columns: around)
    lab, nl = label(gap)
    dmap = distance_transform_edt(gap, sampling=sampling)
    holes = []
    img = np.ones(shape + (3,))
    img[cov] = (0.82, 0.82, 0.84)
    for c_ in range(1, nl + 1):
        m = lab == c_
        w = 2 * dmap[m].max()
        col = (0.95, 0.75, 0.2) if w <= a.wide else (0.85, 0.1, 0.1)
        img[m] = col
        if w > a.wide and m.sum() > 4:
            ii = np.argwhere(m).mean(0)
            yy = ext[2] + ii[0] * a.step
            xx = ext[0] + ii[1] * a.step
            border = set(who.reshape(shape)[np.pad(m, 1)[2:, 1:-1] | np.pad(m, 1)[:-2, 1:-1] | np.pad(m, 1)[1:-1, 2:] | np.pad(m, 1)[1:-1, :-2]].tolist()) - {-1}
            holes.append((round(w, 1), int(m.sum()), round(xx), round(yy), sorted(names[b] for b in border)[:4]))
    holes.sort(reverse=True)
    for h in holes[:30]:
        print(f"gap {h[0]:5.1f} mm wide, {h[1]:5d} px at ({h[2]}, {h[3]}) between {h[4]}")
    print(f"gap_audit: {len(holes)} gaps wider than {a.wide} mm")
    plt.figure(figsize=(16, 8))
    plt.imshow(img, origin="lower", extent=ext, aspect="auto")
    plt.xlabel("around (deg, 0 = ahead)")
    plt.ylabel(ylab)
    plt.title(f"gaps: yellow = panel lines (<= {a.wide:g} mm), red = holes")
    plt.savefig(a.out, dpi=70)
    return 0


if __name__ == "__main__":
    sys.exit(main())
