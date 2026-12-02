"""A reference STEP: what it is made of, and how far a model is from it.

    python -m cad_bench.reference.match describe ref.step                 # its faces: kind, size, radii, axes
    python -m cad_bench.reference.match compare mine.step ref.step        # surface deviation, both ways
    python -m cad_bench.reference.match compare prog.py ref.step          # (a program: its ``result``)
    python -m cad_bench.reference.match describe ref.stl                  # a mesh: its bodies (size, area, thickness)
    python -m cad_bench.reference.match compare prog.py ref.stl           # against a mesh reference (an STL / OBJ)
    python -m cad_bench.reference.match bodies prog.py ref.stl            # ... body by body (each part of the program
                                                                          #     paired with the body nearest its centre)

Why (Oct 11): asked to rebuild the owner's head from scratch, the first attempt looked plausible and was 36 mm off;
only measuring showed it, and three rounds of measuring got 95 % of the surface within 0.5 mm. describe() is how the
construction was read (a sphere and a torus about one axis, three cylindrical walls): a rebuild from those numbers is
reverse engineering, say so. deviation() samples each surface and takes the distance to the other's mesh: both ways,
because a missing feature only shows from the reference's side and an extra one only from the model's.
"""
import math
import os
import runpy
import sys

import numpy as np


def _grid(face, cell):
    """(vertices, triangles) of a face from its own parameters: a u, v grid of about ``cell`` mm, the cells whose
    centre is inside the face. For a face the kernel's mesher gets wrong; its edge is stepped by up to a cell"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON
    from OCP.gp import gp_Pnt2d
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face.wrapped)
    sf = BRepAdaptor_Surface(face.wrapped)
    at = lambda u, v: (lambda p: (p.X(), p.Y(), p.Z()))(sf.Value(u, v))
    um, vm = (u0 + u1) / 2, (v0 + v1) / 2
    # each direction's length along the surface, not end to end: round a closed section the ends are the same point
    # (a fuselage came out with 8 facets round it)
    path = lambda pts: float(np.linalg.norm(np.diff(np.array(pts), axis=0), axis=1).sum()) + 1e-9
    lu = path([at(u, vm) for u in np.linspace(u0, u1, 33)])
    lv = path([at(um, v) for v in np.linspace(v0, v1, 33)])
    nu, nv = int(min(600, max(8, lu * 1.6 / cell))), int(min(600, max(8, lv * 1.6 / cell)))   # (1.6: a chord is short of its arc)
    us, vs = np.linspace(u0, u1, nu + 1), np.linspace(v0, v1, nv + 1)
    P = np.array([[at(u, v) for v in vs] for u in us]).reshape(-1, 3)
    cls, tris = BRepClass_FaceClassifier(), []
    for i in range(nu):
        for k in range(nv):
            cls.Perform(face.wrapped, gp_Pnt2d((us[i] + us[i + 1]) / 2, (vs[k] + vs[k + 1]) / 2), 1e-7)
            if cls.State() in (TopAbs_IN, TopAbs_ON):
                a, b, c, d = i * (nv + 1) + k, (i + 1) * (nv + 1) + k, (i + 1) * (nv + 1) + k + 1, i * (nv + 1) + k + 1
                tris += [(a, b, c), (a, c, d)]
    return P, np.array(tris).reshape(-1, 3)


def mesh(shape, tol=0.05, ang=0.1, report=None):
    """a trimesh of the shape, every face checked. The kernel's mesher is asked first (build123d's tessellate() drops
    faces on some skins); then each face's largest triangles are measured against the face itself, and a face left
    without triangles, or whose triangles stand more than 0.3 mm off it, is meshed again from its own parameters. (It
    happens: on this head's two large cylindrical walls the mesher's triangles were 5 mm off at every tolerance asked,
    which read as a 6 mm error of the model.) ``report``: a list that gets (kind, area, error mm) of each such face"""
    import build123d as bd
    import trimesh
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    BRepTools.Clean_s(shape.wrapped)
    BRepMesh_IncrementalMesh(shape.wrapped, tol, False, ang, True)
    vs, fs, n = [], [], 0
    for q in shape.faces():
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(q.wrapped, loc)
        P = T = None
        if t is not None and t.NbTriangles():
            tr = loc.Transformation()
            P = np.array([(lambda p: (p.X(), p.Y(), p.Z()))(t.Node(k).Transformed(tr)) for k in range(1, t.NbNodes() + 1)])
            T = np.array([t.Triangle(k).Get() for k in range(1, t.NbTriangles() + 1)]) - 1
            if q.wrapped.Orientation() == TopAbs_REVERSED:
                T = T[:, [0, 2, 1]]
            big = np.argsort(-np.linalg.norm(np.cross(P[T][:, 1] - P[T][:, 0], P[T][:, 2] - P[T][:, 0]), axis=1))[:4]
            err = max(q.distance_to(bd.Vertex(*P[T[i]].mean(axis=0))) for i in big)
        else:
            err = float("inf")
        if err > 0.3:
            if report is not None:
                report.append((str(q.geom_type).split(".")[-1], round(q.area), round(float(err), 2)))
            try:
                P, T = _grid(q, max(1.0, 8.0 * tol, math.sqrt(q.area) / 250.0))   # (1 mm on every such face of a
                #  30 m model made a 29-million-element mesh and ran the machine out of memory, twice)
            except Exception:
                if P is None:
                    continue
        vs.append(P)
        fs.append(T + n)
        n += len(P)
    return trimesh.Trimesh(np.vstack(vs), np.vstack(fs), process=False)


def describe(shape):
    """[{kind, area, bbox, and what defines it}] for every face, largest first"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    xyz = lambda p: tuple(round(v, 2) for v in (p.X(), p.Y(), p.Z()))
    out = []
    for f in shape.faces():
        a, kind = BRepAdaptor_Surface(f.wrapped), str(f.geom_type).split(".")[-1]
        d = {"kind": kind, "area": round(f.area, 1), "bbox": [round(v, 1) for v in (*f.bounding_box().min, *f.bounding_box().max)]}
        if kind == "SPHERE":
            d.update(r=round(a.Sphere().Radius(), 2), centre=xyz(a.Sphere().Location()))
        elif kind == "CYLINDER":
            c = a.Cylinder()
            d.update(r=round(c.Radius(), 2), through=xyz(c.Location()), axis=xyz(c.Axis().Direction()))
        elif kind == "TORUS":
            t = a.Torus()
            d.update(R=round(t.MajorRadius(), 2), r=round(t.MinorRadius(), 2), centre=xyz(t.Location()), axis=xyz(t.Axis().Direction()))
        elif kind == "PLANE":
            d.update(through=xyz(a.Plane().Location()), normal=xyz(a.Plane().Axis().Direction()))
        elif kind == "CONE":
            d.update(half_angle=round(float(np.degrees(a.Cone().SemiAngle())), 2), axis=xyz(a.Cone().Axis().Direction()))
        out.append(d)
    return sorted(out, key=lambda d: -d["area"])


def one_body(shape):
    """a reference in several touching solids (a shell and its visor) as one: the faces between them are not surface"""
    sol = list(shape.solids())
    if len(sol) < 2:
        return shape
    out = sol[0]
    for s in sol[1:]:
        out = out + s
    return out


def deviation(mine, ref, n=20000, seed=0):
    """{"mine_to_ref": {...}, "ref_to_mine": {...}}: median / p90 / p99 / worst (mm), the share within 0.5 mm and
    where the worst point is. mine_to_ref finds what the model has and the reference has not; ref_to_mine the reverse"""
    import trimesh
    remeshed = {"mine": [], "ref": []}
    A = mine if _is_mesh(mine) else mesh(mine, report=remeshed["mine"])
    B = ref if _is_mesh(ref) else mesh(one_body(ref), report=remeshed["ref"])
    out = {"remeshed": remeshed}
    for name, P, Q in (("mine_to_ref", A, B), ("ref_to_mine", B, A)):
        pts = trimesh.sample.sample_surface(P, n, seed=seed)[0]
        d = np.abs(trimesh.proximity.closest_point(Q, pts)[1])
        out[name] = {"median": float(np.median(d)), "p90": float(np.percentile(d, 90)), "p99": float(np.percentile(d, 99)),
                     "worst": float(d.max()), "worst_at": [round(float(v), 1) for v in pts[int(np.argmax(d))]],
                     "within_0.5mm": float((d < 0.5).mean())}
    return out


MESH_EXT = (".stl", ".obj", ".ply", ".off", ".glb")


def _is_mesh(x):
    return hasattr(x, "faces") and hasattr(x, "vertices") and not callable(getattr(x, "faces"))


_PROGRAM = {}


def load(path, parts=False):
    """a program's ``result`` (or with ``parts`` its parts dict), a STEP, or a mesh file (one trimesh, vertices merged).
    A mesh loaded after a program that declares ``REFERENCE_TRANSFORM`` (4 x 4, the reference's frame to the
    program's) is moved by it: a rebuild may sit in its own frame and still be measured against the file as it is"""
    import build123d as bd
    if path.endswith(".py"):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "occ_services"))
        ns = runpy.run_path(path)
        _PROGRAM["transform"] = ns.get("REFERENCE_TRANSFORM")
        return ns["parts"] if parts else ns["result"]
    if path.lower().endswith(MESH_EXT):
        import trimesh
        m = trimesh.load(path, force="mesh")
        m.merge_vertices(digits_vertex=3)
        if _PROGRAM.get("transform") is not None:
            m.apply_transform(np.asarray(_PROGRAM["transform"], float))
        return m
    return bd.import_step(path)


def describe_mesh(m, min_share=0.002):
    """[{body, faces, area, volume, thickness, bbox}] of a mesh's bodies, largest first: thickness = 2 volume / area,
    the wall of a closed thin panel"""
    bodies = sorted(m.split(only_watertight=False), key=lambda b: -b.area)
    total = sum(b.area for b in bodies)
    out = []
    for i, b in enumerate(bodies):
        if b.area < min_share * total:
            continue
        d = {"body": i, "faces": len(b.faces), "area": round(float(b.area), 1), "closed": bool(b.is_watertight),
             "bbox": [round(float(v), 1) for v in (*b.bounds[0], *b.bounds[1])]}
        if b.is_watertight:
            d.update(volume=round(float(b.volume), 1), thickness=round(float(2 * b.volume / b.area), 2))
        out.append(d)
    return out, len(bodies) - len(out)


def by_body(parts, ref, min_share=0.002, n=6000):
    """each part paired with the reference body nearest its centre: {part: (body index, deviation both ways)}"""
    import trimesh
    bodies = sorted(ref.split(only_watertight=False), key=lambda b: -b.area)
    total = sum(b.area for b in bodies)
    bodies = [b for b in bodies if b.area > min_share * total]
    cs = np.array([b.centroid for b in bodies])
    out = {}
    for name, shp in parts.items():
        A = mesh(shp)
        j = int(np.argmin(np.linalg.norm(cs - A.centroid, axis=1)))
        res = {}
        for k, P, Q in (("mine_to_ref", A, bodies[j]), ("ref_to_mine", bodies[j], A)):
            d = np.abs(trimesh.proximity.closest_point(Q, trimesh.sample.sample_surface(P, n, seed=0)[0])[1])
            res[k] = {"median": float(np.median(d)), "p99": float(np.percentile(d, 99)), "worst": float(d.max())}
        out[name] = (j, res)
    return out


if __name__ == "__main__":
    if sys.argv[1] == "describe" and sys.argv[2].lower().endswith(MESH_EXT):
        bodies, dropped = describe_mesh(load(sys.argv[2]))
        for d in bodies:
            print(f"body {d.pop('body'):3d}", ", ".join(f"{k} {v}" for k, v in d.items()))
        print(f"({dropped} stray bodies under 0.2 % of the area left out)")
    elif sys.argv[1] == "bodies":
        for name, (j, res) in by_body(load(sys.argv[2], parts=True), load(sys.argv[3])).items():
            a, b = res["mine_to_ref"], res["ref_to_mine"]
            print(f"{name:>14} ~ body {j:3d}: mine->ref median {a['median']:.3f} p99 {a['p99']:.2f} worst {a['worst']:.2f} | "
                  f"ref->mine median {b['median']:.3f} p99 {b['p99']:.2f} worst {b['worst']:.2f}")
    elif sys.argv[1] == "describe":
        for d in describe(load(sys.argv[2])):
            print(d.pop("kind").ljust(9), "area", str(d.pop("area")).rjust(8), "bbox", d.pop("bbox"), d or "")
    else:
        res = deviation(load(sys.argv[2]), load(sys.argv[3]))
        for who, faces in res.pop("remeshed").items():
            if faces:
                print(f"({who}: {len(faces)} faces meshed again from their parameters, the kernel's triangles were up to "
                      f"{max(f[2] for f in faces if f[2] < 1e9) if any(f[2] < 1e9 for f in faces) else 'missing'} mm off)")
        for k, v in res.items():
            print(f"{k}: median {v['median']:.2f} mm, 90% within {v['p90']:.2f}, 99% within {v['p99']:.2f}, worst "
                  f"{v['worst']:.1f} at {v['worst_at']}; within 0.5 mm: {100 * v['within_0.5mm']:.0f}%")
