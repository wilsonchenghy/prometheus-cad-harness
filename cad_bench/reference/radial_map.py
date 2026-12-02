"""A styled shell measured against a reference, in the coordinates its outlines are drawn in.

shellpanels draws every panel in (azimuth, elevation) degrees round a centre; this maps a design and a reference the
same way: for each 1-degree direction the outermost surface's distance from the centre (r), and where the surface
steps (a panel line: a reveal, a raised plate's edge). The reference only measures; nothing of it enters the design.

    python -m cad_bench.reference.radial_map design.py ref.stl out.png [--centre x,y,z] [--no-fit | --as-is]

The design program declares REFERENCE_TRANSFORM (the reference's axes to the design's, 4x4: rotation only; scale and
offset are fitted here: the reference scaled to the design's width and moved to match it best). Prints the error
by region (face / crown / side / back / chin) and writes a map: the r difference in colour (red: the design stands
out, blue: it is short), the reference's panel lines black, the design's white; azimuth 0 ahead, left of the map
the wearer's right (as shellpanels draws the right half at negative azimuth)."""
import os
import sys

import numpy as np

STEP_MM = 1.0          # an r jump of this between neighbouring 1-degree bins is a panel line (a reveal or plate edge)


def points(shape_or_mesh, n=3_000_000, seed=0):
    """surface points, evenly spread (a B-rep meshed finely first)"""
    import trimesh
    if hasattr(shape_or_mesh, "vertices") and not callable(getattr(shape_or_mesh, "faces")):
        m = shape_or_mesh
    else:
        from cad_bench.reference.match import mesh
        m = mesh(shape_or_mesh, tol=0.05)
    return trimesh.sample.sample_surface(m, n, seed=seed)[0]


def rmap(P, centre, res=1.0):
    """the outermost r per (azimuth, elevation) bin: an array [elevation -90..90, azimuth -180..180] (NaN: empty)"""
    d = P - np.asarray(centre, float)
    r = np.linalg.norm(d, axis=1)
    az = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    el = np.degrees(np.arcsin(np.clip(d[:, 2] / r, -1, 1)))
    na, ne = int(360 / res), int(180 / res)
    ia = np.clip(((az + 180) / res).astype(int), 0, na - 1)
    ie = np.clip(((el + 90) / res).astype(int), 0, ne - 1)
    out = np.full(ne * na, -np.inf)
    np.maximum.at(out, ie * na + ia, r)
    out[np.isinf(out)] = np.nan
    return out.reshape(ne, na)


def seams(R, step=STEP_MM):
    """bins where r steps by more than ``step`` against a neighbour (a panel line), on the map median-filtered over
    3 x 3 bins first (sampled points leave a bin short here and there: speckle, not a line)"""
    from scipy.ndimage import generic_filter
    R = generic_filter(R, np.nanmedian, size=3, mode="nearest")
    s = np.zeros(R.shape, bool)
    for ax in (0, 1):
        d = np.abs(np.diff(R, axis=ax))
        d = np.nan_to_num(d) > step
        if ax == 0:
            s[1:] |= d
            s[:-1] |= d
        else:
            s[:, 1:] |= d
            s[:, :-1] |= d
    return s


REGIONS = {  # (azimuth range, elevation range) in degrees; first match wins
    "face": ((-50, 50), (-35, 25)),
    "chin": ((-60, 60), (-90, -35)),
    "crown": ((-180, 180), (35, 90)),
    "side": ((-130, 130), (-90, 35)),
    "back": ((-180, 180), (-90, 35)),
}


def region_of(az, el):
    lab = np.full(az.shape, "", object)
    for name, ((a0, a1), (e0, e1)) in REGIONS.items():
        m = (lab == "") & (az >= a0) & (az <= a1) & (el >= e0) & (el <= e1)
        lab[m] = name
    return lab


def fit(Pd, Pr, centre, fit_offset=True):
    """the reference scaled and moved into the design's frame: first to the design's width (Y) and bounding-box
    centre, then the scale (+-15 %) and offset (+-12 mm forward / up) that make the two r maps agree best (median
    |dr|: the shape compared, not the size). Returns the moved reference points and the scale"""
    s0 = np.ptp(Pd[:, 1]) / np.ptp(Pr[:, 1])
    c_d = (Pd.min(0) + Pd.max(0)) / 2

    def place(s, off):
        Q = (Pr - (Pr.min(0) + Pr.max(0)) / 2) * s + c_d
        return Q + off
    if not fit_offset:
        return place(s0, 0.0), s0
    Rd = rmap(Pd[::6], centre, 2.0)
    sub = Pr[::6]

    def err(s, off):
        Q = (sub - (Pr.min(0) + Pr.max(0)) / 2) * s + c_d + off
        return np.nanmedian(np.abs(Rd - rmap(Q, centre, 2.0)))
    best = (np.inf, s0, np.zeros(3))
    for k in np.linspace(0.85, 1.15, 13):
        for dx in np.arange(-12, 12.1, 4):
            for dz in np.arange(-12, 12.1, 4):
                e = err(s0 * k, np.array([dx, 0.0, dz]))
                if e < best[0]:
                    best = (e, s0 * k, np.array([dx, 0.0, dz]))
    _, s, off = best
    for step in (2.0, 1.0, 0.5):                               # refine: a local search
        improved = True
        while improved:
            improved = False
            for ds, dx, dz in [(1.01, 0, 0), (0.99, 0, 0), (1, step, 0), (1, -step, 0), (1, 0, step), (1, 0, -step)]:
                cand = (s * ds, off + np.array([dx, 0.0, dz]))
                e = err(*cand)
                if e < best[0] - 1e-3:
                    best = (e, *cand)
                    s, off = cand
                    improved = True
    return place(s, off), s


def report(Rd, Rr, res=1.0):
    na, ne = Rd.shape[1], Rd.shape[0]
    az, el = np.meshgrid(-180 + res * (np.arange(na) + 0.5), -90 + res * (np.arange(ne) + 0.5))
    lab = region_of(az, el)
    D = Rd - Rr
    out = {}
    for name in REGIONS:
        m = (lab == name) & np.isfinite(D)
        if m.sum() < 20:
            continue
        a = np.abs(D[m])
        out[name] = {"median": round(float(np.median(a)), 1), "p90": round(float(np.percentile(a, 90)), 1),
                     "bias": round(float(np.median(D[m])), 1), "bins": int(m.sum())}
    a = np.abs(D[np.isfinite(D)])
    out["all"] = {"median": round(float(np.median(a)), 1), "p90": round(float(np.percentile(a, 90)), 1)}
    sd, sr = seams(Rd), seams(Rr)
    from scipy.ndimage import distance_transform_edt
    dist_to_ref = distance_transform_edt(~sr) * res               # degrees from each design seam to a reference one
    dist_to_des = distance_transform_edt(~sd) * res
    out["seams"] = {"design_off_deg_median": round(float(np.median(dist_to_ref[sd])), 1) if sd.any() else None,
                    "reference_missed_deg_median": round(float(np.median(dist_to_des[sr])), 1) if sr.any() else None}
    return out, D, sd, sr


def draw(D, sd, sr, path, lim=10.0, res=1.0, title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(18, 9), dpi=110)
    im = ax.imshow(np.clip(D, -lim, lim), origin="lower", cmap="RdBu_r", vmin=-lim, vmax=lim,
                   extent=(-180, 180, -90, 90), interpolation="nearest")
    ys, xs = np.nonzero(sr)
    ax.scatter(-180 + res * (xs + 0.5), -90 + res * (ys + 0.5), s=1.2, c="k", marker="s", lw=0)
    ys, xs = np.nonzero(sd)
    ax.scatter(-180 + res * (xs + 0.5), -90 + res * (ys + 0.5), s=1.2, c="w", marker="s", lw=0)
    ax.set_xticks(range(-180, 181, 30))
    ax.set_yticks(range(-90, 91, 15))
    ax.grid(alpha=0.25)
    ax.set_xlabel("azimuth (deg; 0 ahead, negative the wearer's right)")
    ax.set_ylabel("elevation (deg)")
    ax.set_title(title)
    fig.colorbar(im, ax=ax, fraction=0.02, label="design r - reference r (mm)")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main(argv):
    import json
    import runpy
    args = [a for a in argv if not a.startswith("--")]
    opts = dict(a[2:].split("=", 1) if "=" in a else (a[2:], "1") for a in argv if a.startswith("--"))
    prog, ref, out = args
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "occ_services"))
    ns = runpy.run_path(prog)
    centre = np.array([float(x) for x in opts["centre"].split(",")]) if "centre" in opts else \
        np.asarray(ns.get("REFERENCE_CENTRE", (0.0, 0.0, 0.0)), float)
    import trimesh
    m = trimesh.load(ref, force="mesh")
    if ns.get("REFERENCE_TRANSFORM") is not None:
        m.apply_transform(np.asarray(ns["REFERENCE_TRANSFORM"], float))
    shape = ns.get("result")
    if ns.get("MEASURE_PARTS"):                    # only these parts (the shell, not the lit lenses behind it)
        import build123d as bd
        shape = bd.Compound(children=[ns["parts"][n] for n in ns["MEASURE_PARTS"]])
    Pd = points(shape)
    Pr = points(m)
    if "as-is" in opts:                            # the reference where REFERENCE_TRANSFORM puts it: no scale, no move
        Q, s = Pr, 1.0
    else:
        Q, s = fit(Pd, Pr, centre, fit_offset="no-fit" not in opts)
    Rd, Rr = rmap(Pd, centre), rmap(Q, centre)
    rep, D, sd, sr = report(Rd, Rr)
    rep["reference_scale"] = round(float(s), 4)
    print(json.dumps(rep, indent=1))
    if "save" in opts:                             # the maps, for tuning a design's surface function against them
        np.savez_compressed(opts["save"], design=Rd, reference=Rr, centre=centre, scale=s)
    draw(D, sd, sr, out, title=f"{os.path.basename(prog)} vs {os.path.basename(ref)} (x{s:.3f}): median |dr| "
                                f"{rep['all']['median']} mm, p90 {rep['all']['p90']} mm")


if __name__ == "__main__":
    main(sys.argv[1:])
