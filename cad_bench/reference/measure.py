"""
Measure printed parts the way a design reviewer would, so our parts can be compared with a proven reference
(the LeRobot SO-101 leader arm, TheRobotStudio/SO-ARM100, Apache-2.0):

    python -m cad_bench.reference.measure <step files or a program.py> [--parts a,b]

Per part: bbox, volume and PLA mass (1.24 g/cm3 at 100 % infill, and ~45 % of that as printed with walls),
wall-thickness distribution (ray cast inward from 3000 surface samples: p10 / median), fillet radii (convex and
concave cylindrical/toroidal faces under 6 mm), screw holes by diameter, and the fraction of the surface that is
flat (a proxy for "boxy").
"""

import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "occ_services"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


def _load(path: str):
    from build123d import import_step
    return import_step(path)


def _mesh(shape):
    import tempfile, trimesh
    from build123d import export_stl
    with tempfile.NamedTemporaryFile(suffix=".stl") as f:
        export_stl(shape, f.name, tolerance=0.05, angular_tolerance=0.2)
        return trimesh.load(f.name, force="mesh")


def measure(shape, name: str = "") -> dict:
    from build123d import GeomType
    m = _mesh(shape)
    bb = shape.bounding_box()
    vol = shape.volume
    # wall thickness: from surface samples, cast inward and take the first hit
    pts, fi = m.sample(3000, return_index=True)
    nrm = m.face_normals[fi]
    origins = pts - nrm * 1e-3
    loc, idx_ray, _ = m.ray.intersects_location(origins, -nrm, multiple_hits=False)
    d = np.linalg.norm(loc - origins[idx_ray], axis=1) if len(loc) else np.array([0.0])
    d = d[(d > 0.05) & (d < 60)]
    # faces
    radii_convex, radii_concave, holes = [], [], Counter()
    area_total, area_flat = 0.0, 0.0
    for f in shape.faces():
        a = f.area
        area_total += a
        gt = f.geom_type
        if gt == GeomType.PLANE:
            area_flat += a
        elif gt in (GeomType.CYLINDER, GeomType.TORUS):
            try:
                r = f.radius if gt == GeomType.CYLINDER else f.minor_radius
            except Exception:
                continue
            # concave if the face normal points toward its axis (a hole or an inside fillet)
            c = f.center()
            n = f.normal_at(c)
            try:
                ax = f.axis_of_rotation if hasattr(f, "axis_of_rotation") else None
            except Exception:
                ax = None
            concave = False
            if gt == GeomType.CYLINDER and ax is not None:
                o, dv = np.array(tuple(ax.position)), np.array(tuple(ax.direction))
                p = np.array(tuple(c))
                radial = (p - o) - np.dot(p - o, dv) * dv
                concave = float(np.dot(radial, np.array(tuple(n)))) < 0
            if r is None:
                continue
            if gt == GeomType.CYLINDER and concave and 0.7 <= r <= 3.5 and f.area / (2 * np.pi * r) > 1.5:
                holes[round(2 * r, 1)] += 1
            elif r is not None and r < 6:
                (radii_concave if concave else radii_convex).append(round(r, 2))
    return {
        "part": name, "bbox": [round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
        "volume_cm3": round(vol / 1000, 2), "mass_g_solid": round(vol / 1000 * 1.24, 1),
        "wall_p10": round(float(np.percentile(d, 10)), 2), "wall_median": round(float(np.median(d)), 2),
        "flat_area_frac": round(area_flat / max(area_total, 1e-9), 2),
        "fillets_convex": dict(Counter(radii_convex).most_common(4)),
        "fillets_concave": dict(Counter(radii_concave).most_common(4)),
        "n_fillet_faces": len(radii_convex) + len(radii_concave),
        "holes_d": dict(sorted(holes.items())),
    }


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opts = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--"))
    rows = []
    for a in args:
        if a.endswith(".py"):
            import runpy
            g = runpy.run_path(a)
            want = opts.get("parts", "").split(",") if opts.get("parts") else list(g["parts"])
            for n in want:
                rows.append(measure(g["parts"][n], n))
        else:
            rows.append(measure(_load(a), Path(a).stem))
    for r in rows:
        print(json.dumps(r))


if __name__ == "__main__":
    main()
