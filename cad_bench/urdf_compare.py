"""A reference robot's URDF, posed, rendered beside our model: the check before believing a copy looks right.

    python -m cad_bench.urdf_compare robot.urdf out/model.stl cmp.png [--q joint2=90,joint3=90] [--views iso,front,right]

Meshes resolve beside the URDF (package:// and assets/ prefixes dropped, then by file name). Our model must be in
the URDF's frame (mm). Dec 9: the YAM and OpenArm copies were each corrected against this (a slanted forearm where
the real one is level; thin rods where the real links are full-width shells).
"""
import argparse
import os
import xml.etree.ElementTree as E

import numpy as np
import trimesh


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def _H(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def _origin(el):
    o = el.find("origin") if el is not None else None
    if o is None:
        return np.eye(4)
    return _H(_rpy(*[float(v) for v in o.get("rpy", "0 0 0").split()]), [float(v) for v in o.get("xyz", "0 0 0").split()])


def _mesh_path(urdf, fn):
    here = os.path.dirname(os.path.abspath(urdf))
    fn = fn.split("://", 1)[-1]
    for cand in (os.path.join(here, fn), os.path.join(here, *fn.split("/")[1:]), os.path.join(here, os.path.basename(fn))):
        if os.path.exists(cand):
            return cand
    for root, _, files in os.walk(here):
        if os.path.basename(fn) in files:
            return os.path.join(root, os.path.basename(fn))
    raise FileNotFoundError(f"urdf_compare: no mesh {fn} beside {urdf}")


def posed_mesh(urdf: str, q_deg: dict = None, links=None) -> trimesh.Trimesh:
    """the URDF's visual meshes at joint angles q (degrees, by joint name; others 0), in mm; ``links``: only those"""
    q_deg = q_deg or {}
    r = E.parse(urdf).getroot()
    child_of = {j.find("child").get("link") for j in r.findall("joint")}
    T = {L.get("name"): np.eye(4) for L in r.findall("link") if L.get("name") not in child_of}
    joints = r.findall("joint")
    while joints:                                   # (parents before children, whatever the file's order)
        left = []
        for j in joints:
            p, c = j.find("parent").get("link"), j.find("child").get("link")
            if p not in T:
                left.append(j)
                continue
            M = T[p] @ _origin(j)
            if j.get("type") in ("revolute", "continuous") and j.get("name") in q_deg:
                ax = j.find("axis")
                a = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
                a /= np.linalg.norm(a)
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                t = np.radians(q_deg[j.get("name")])
                M = M @ _H(np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K, [0, 0, 0])
            T[c] = M
        if len(left) == len(joints):
            break
        joints = left
    parts = []
    for L in r.findall("link"):
        if links is not None and L.get("name") not in links:
            continue
        for v in L.findall("visual"):
            m = v.find("geometry/mesh")
            if m is None or L.get("name") not in T:
                continue
            mesh = trimesh.load(_mesh_path(urdf, m.get("filename")), force="mesh")
            s = [float(x) for x in m.get("scale", "1 1 1").split()]
            mesh.apply_scale(s)
            mesh.apply_transform(T[L.get("name")] @ _origin(v))
            parts.append(mesh)
    out = trimesh.util.concatenate(parts)
    out.apply_scale(1000.0)
    return out


def compare(urdf, model, out_png, q_deg=None, views=("iso", "front", "right"), size=340):
    from PIL import Image
    from occ_services.render_mesh import load_mesh, render_view
    ref, ours = posed_mesh(urdf, q_deg), load_mesh(model)
    sheet = Image.new("RGB", ((size + 10) * len(views), 2 * size + 10), "white")
    for i, v in enumerate(views):
        sheet.paste(render_view(ref, v, size, label="reference " + v), ((size + 10) * i, 0))
        sheet.paste(render_view(ours, v, size, label="ours " + v), ((size + 10) * i, size + 10))
    sheet.save(out_png)
    return {"reference_bounds": ref.bounds.round(1).tolist(), "ours_bounds": ours.bounds.round(1).tolist()}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf"), ap.add_argument("model"), ap.add_argument("out")
    ap.add_argument("--q", default="", help="joint=deg,joint=deg")
    ap.add_argument("--views", default="iso,front,right")
    a = ap.parse_args()
    q = {k: float(v) for k, v in (p.split("=") for p in a.q.split(",") if p)}
    print(compare(a.urdf, a.model, a.out, q, tuple(a.views.split(","))))
