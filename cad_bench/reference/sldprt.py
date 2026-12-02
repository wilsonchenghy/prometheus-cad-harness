"""A SolidWorks part (.SLDPRT, 2015+) read without SolidWorks: its sections, and its display mesh as an STL.

    python -m cad_bench.reference.sldprt sections part.SLDPRT            # the file's sections: name, sizes
    python -m cad_bench.reference.sldprt mesh part.SLDPRT out.stl        # the display tessellation of every face

Why (Oct 12): the owner's GrabCAD Iron Man helmet came as SLDPRT files and one STL; nothing here reads SolidWorks.
What a 2015+ file holds (worked out from the helmet's two parts):
  - sections, each: the marker 14 00 06 00 08 00, a u32 magic, a u32 id, u32 compressed size, u32 size, u32 name
    length, the name (each byte's two nibbles swapped: "Contents/DisplayLists"), then the data in raw deflate;
  - "Contents/Config-0-Partition": the exact B-rep, a Parasolid binary transmit file ("PS\\0\\0 ... TRANSMIT FILE
    (partition)") in zlib chunks of 1 MB. Nothing here reads Parasolid (the format is documented by Siemens; a
    reader is open work): the B-rep stays out of reach;
  - "Contents/DisplayLists": the tessellation SolidWorks draws, per face: the triangle count, the strip count, 4 8 2,
    the strip count again, each strip's length, then 12 100 2 and the vertex count, the vertices (float32 x y z in
    metres), then 12 100 2 again, the count and the per-vertex normals. Triangle strips; the normals settle each
    triangle's winding. Bodies come out as closed meshes (the helmet's matched its STL to the triangle).
It is reverse engineering of an undocumented format: check a decoded mesh against a render of the part.
"""
import re
import struct
import sys
import zlib

import numpy as np

MARK = b"\x14\x00\x06\x00\x08\x00"


def sections(path):
    """{name: bytes} of every section that inflates (later copies of a name are kept as name#2, ...)"""
    data = open(path, "rb").read()
    out = {}
    for m in re.finditer(re.escape(MARK), data):
        o = m.start()
        try:
            _, _, csz, usz, nl = struct.unpack("<5I", data[o + 6:o + 26])
        except struct.error:
            continue
        if nl > 512 or csz > len(data):
            continue
        name = bytes(((b >> 4) | (b << 4)) & 0xFF for b in data[o + 26:o + 26 + nl]).decode("latin1")
        try:
            raw = zlib.decompress(data[o + 26 + nl:o + 26 + nl + csz], -15)
        except zlib.error:
            continue
        k, base = 2, name
        while name in out:
            name, k = f"{base}#{k}", k + 1
        out[name] = raw
    return out


def display_mesh(path_or_bytes):
    """the display lists' triangle strips as one trimesh (mm)"""
    import trimesh
    d = path_or_bytes if isinstance(path_or_bytes, bytes) else sections(path_or_bytes)["Contents/DisplayLists"]
    mk = struct.pack("<3i", 12, 100, 2)
    V, F, nv, normals_at = [], [], 0, set()
    for m in re.finditer(re.escape(mk), d):
        o = m.start()
        if o in normals_at:
            continue
        n = struct.unpack_from("<i", d, o + 12)[0]
        if not (3 <= n <= 500000) or o + 16 + n * 12 > len(d):
            continue
        lens, j, s = [], o - 4, 0                         # the strip lengths sit just before the marker
        while s < n and j > 0:
            L = struct.unpack_from("<i", d, j)[0]
            if L < 3 or L > n:
                break
            lens.insert(0, L)
            s += L
            j -= 4
        if s != n or struct.unpack_from("<i", d, j)[0] != len(lens):
            continue
        P = np.frombuffer(d, "<f4", count=n * 3, offset=o + 16).reshape(-1, 3).astype(float)
        if not np.isfinite(P).all() or np.abs(P).max() > 10:
            continue
        e = o + 16 + n * 12
        N = None
        if d[e:e + 12] == mk and struct.unpack_from("<i", d, e + 12)[0] == n:
            N = np.frombuffer(d, "<f4", count=n * 3, offset=e + 16).reshape(-1, 3).astype(float)
            normals_at.add(e)
        b = 0
        for L in lens:
            for t in range(L - 2):
                tri = [b + t, b + t + 1, b + t + 2] if t % 2 == 0 else [b + t + 1, b + t, b + t + 2]
                if N is not None:
                    fn = np.cross(P[tri[1]] - P[tri[0]], P[tri[2]] - P[tri[0]])
                    if fn @ (N[tri[0]] + N[tri[1]] + N[tri[2]]) < 0:
                        tri = [tri[0], tri[2], tri[1]]
                F.append([x + nv for x in tri])
            b += L
        V.append(P)
        nv += n
    m = trimesh.Trimesh(np.vstack(V) * 1000.0, np.array(F), process=True)
    m.remove_unreferenced_vertices()
    return m


if __name__ == "__main__":
    if sys.argv[1] == "sections":
        for k, v in sections(sys.argv[2]).items():
            head = v[:48]
            tag = " (Parasolid inside)" if b"TRANSMIT FILE" in v[:1 << 20] or b"\x78\x01" in v[:64] and k.endswith("Partition") else ""
            print(f"{len(v):>10}  {k}{tag}")
    else:
        m = display_mesh(sys.argv[2])
        m.export(sys.argv[3])
        print(f"{len(m.faces)} triangles, {len(m.split(only_watertight=False))} bodies, bounds {m.bounds.round(1).tolist()}")
