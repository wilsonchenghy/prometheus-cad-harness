"""A STEP assembly (an Onshape / SolidWorks export) as named parts for a harness program.

    from step_assembly import step_leaves, step_parts
    leaves = step_leaves("hand.step.xz")          # [{"path": "finger_assem-12 <1>/proximal_assem-1 <1>/...", "name",
                                                  #   "bbox": [x0, y0, z0, x1, y1, z1], "k"}, ...] in assembly coords
    parts = step_parts("hand.step.xz", group)     # group(leaf) -> part name (leaves sharing a name are one part) or None

The file is read once (XCAF: names and placements) and every leaf solid is cached as a BREP under
``~/.cache/prometheus/step_assembly/<sha1 of the file>/``, so a program re-run per MOTION pose loads its parts in
seconds instead of re-reading a 20 MB STEP. ``.xz`` / ``.gz`` compressed files are read as they are.
A leaf that is a bare shell (no solid: some CAD exports write thin shells as surfaces) is kept as it is and flagged
``"shell": True`` in its index entry: it renders, but it has no volume for the checks.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from typing import Callable, Dict, List, Optional

CACHE = Path(os.environ.get("PROMETHEUS_STEP_CACHE", str(Path.home() / ".cache" / "prometheus" / "step_assembly")))
_LEAVES: Dict[str, List[dict]] = {}
_SHAPES: Dict[str, object] = {}


def _raw(path: str) -> bytes:
    p = str(path)
    if p.endswith(".xz"):
        import lzma
        return lzma.open(p).read()
    if p.endswith(".gz"):
        import gzip
        return gzip.open(p).read()
    return Path(p).read_bytes()


def _key(path: str) -> str:
    h = hashlib.sha1()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()[:16]


def _dump(path: str, out: Path) -> List[dict]:
    """read the STEP through XCAF and write every leaf (in assembly coordinates) as a BREP"""
    import tempfile
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepTools import BRepTools
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    try:
        from OCP.TDF import TDF_LabelSequence
    except ImportError:                                   # OCP 8 moved the NCollection sequences
        from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence

    src = str(path)
    tmp = None
    if src.endswith((".xz", ".gz")):
        tmp = tempfile.NamedTemporaryFile(suffix=".step", delete=False)
        tmp.write(_raw(src))
        tmp.close()
        src = tmp.name
    try:
        doc = TDocStd_Document(TCollection_ExtendedString("step"))
        rd = STEPCAFControl_Reader()
        rd.SetNameMode(True)
        if rd.ReadFile(src) != 1 or not rd.Transfer(doc):
            raise ValueError(f"could not read STEP {path}")
    finally:
        if tmp is not None:
            os.unlink(tmp.name)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name_of(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else ""

    out.mkdir(parents=True, exist_ok=True)
    index: List[dict] = []

    def walk(lab, loc, trail):
        if st.IsAssembly_s(lab):
            comps = TDF_LabelSequence()
            st.GetComponents_s(lab, comps, False)
            for i in range(1, comps.Length() + 1):
                c = comps.Value(i)
                ref = TDF_Label()
                st.GetReferredShape_s(c, ref)
                walk(ref, loc.Multiplied(st.GetLocation_s(c)), trail + [name_of(c)])
            return
        shape = st.GetShape_s(lab).Moved(loc)
        k = len(index)
        BRepTools.Write_s(shape, str(out / f"p{k:04d}.brep"))
        b = Bnd_Box()
        BRepBndLib.Add_s(shape, b)
        ex = TopExp_Explorer(shape, TopAbs_SOLID)
        index.append({"k": k, "path": "/".join(trail[1:]), "name": name_of(lab),
                      "bbox": [round(v, 3) for v in (b.CornerMin().X(), b.CornerMin().Y(), b.CornerMin().Z(),
                                                       b.CornerMax().X(), b.CornerMax().Y(), b.CornerMax().Z())],
                      "shell": not ex.More()})

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), [name_of(free.Value(i))])
    (out / "index.json").write_text(json.dumps(index))
    return index


def step_leaves(path: str) -> List[dict]:
    """every leaf part of the assembly: its instance path (component names joined by "/"), part name, bbox"""
    path = str(path)
    if path not in _LEAVES:
        d = CACHE / _key(path)
        idx = d / "index.json"
        leaves = json.loads(idx.read_text()) if idx.exists() else _dump(path, d)
        for e in leaves:
            e["file"] = str(d / f"p{e['k']:04d}.brep")
        _LEAVES[path] = leaves
    return _LEAVES[path]


def leaf_shape(leaf: dict):
    """the leaf's shape in assembly coordinates (build123d Solid / Shell / Compound)"""
    f = leaf["file"]
    if f not in _SHAPES:
        import build123d as bd
        from OCP.BRep import BRep_Builder
        from OCP.BRepTools import BRepTools
        from OCP.TopoDS import TopoDS_Shape
        s = TopoDS_Shape()
        BRepTools.Read_s(s, f, BRep_Builder())
        _SHAPES[f] = bd.Shape.cast(s)          # not Compound(s): a Compound around a lone solid reports no volume
    return _SHAPES[f]


def step_parts(path: str, group: Callable[[dict], Optional[str]]) -> Dict[str, object]:
    """the assembly as {part name: shape}: ``group(leaf)`` names the part each leaf belongs to (None drops it);
    leaves with the same name become one Compound (a bearing's races and balls, a sub-assembly bought as one)"""
    import build123d as bd
    out: Dict[str, list] = {}
    for leaf in step_leaves(path):
        n = group(leaf)
        if n:
            out.setdefault(n, []).append(leaf_shape(leaf))
    return {n: (v[0] if len(v) == 1 else bd.Compound(children=v)) for n, v in out.items()}


_MEMO: Dict[object, object] = {}


def memo(key, build: Callable[[], object], disk: bool = False):
    """``build()`` once per process for ``key`` (hashable): MOTION re-runs the whole program per pose, and expensive
    pure geometry (tendon channels cut through imported parts, say) is the same every time. Shapes come back as
    they were built: do not modify them in place. ``disk=True`` also keeps the result across processes (BREP for a
    shape, JSON for numbers; a (shape, number) pair works), keyed by ``repr(key)``: put everything the build depends on
    in the key (a file hash, the parameters)."""
    if key in _MEMO:
        return _MEMO[key]
    if len(_MEMO) > 500:
        _MEMO.clear()
    if not disk:
        _MEMO[key] = build()
        return _MEMO[key]
    import build123d as bd
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.TopoDS import TopoDS_Shape
    h = hashlib.sha1(repr((2, key)).encode()).hexdigest()[:20]    # (2: stored without triangulation)
    d = CACHE / "memo"
    f_shape, f_val = d / f"{h}.brep", d / f"{h}.json"
    out, hit = None, False
    if f_val.exists():
        try:
            meta = json.loads(f_val.read_text())
            shape = None
            if meta.get("shape"):
                s = TopoDS_Shape()
                BRepTools.Read_s(s, str(f_shape), BRep_Builder())
                # (a BREP cut short by a full disk reads as a null shape: rebuild it, never hand back None)
                shape = None if s.IsNull() else bd.Shape.cast(s)
            v = meta.get("value")
            hit = shape is not None or not meta.get("shape")
            out = (shape, v) if meta.get("pair") else (shape if meta.get("shape") else v)
        except Exception:                                                       # noqa: BLE001
            hit = False
    if not hit:
        out = build()
        d.mkdir(parents=True, exist_ok=True)
        shape, v, pair = (out[0], out[1], True) if isinstance(out, tuple) else \
            ((out, None, False) if hasattr(out, "wrapped") else (None, out, False))
        # (written to temporary names and renamed: a write that fails part way leaves no entry, not a broken one)
        if shape is not None:
            tmp = f_shape.with_suffix(f".brep.{os.getpid()}.tmp")    # (per process: two writers of one key raced)
            from OCP.TopTools import TopTools_FormatVersion   # (without the faces' triangulation, which later
            BRepTools.Write_s(shape.wrapped, str(tmp), False, False,      # meshing would reuse: as built afresh)
                              TopTools_FormatVersion.TopTools_FormatVersion_CURRENT)
            s = TopoDS_Shape()                         # the shape as every later run reads it back (a BREP round
            try:                                       # trip is not bit-identical): the filling run returns the
                BRepTools.Read_s(s, str(tmp), BRep_Builder())   # same, so run 1 == run 2 and no content cache
            except Exception:                          # noqa: BLE001  (incr, reactive, the check store) misses
                s = TopoDS_Shape()                     # once more after a cold build
            if not s.IsNull():
                shape = bd.Shape.cast(s)
                out = (shape, v) if pair else shape
            tmp.replace(f_shape)
        tmp = f_val.with_suffix(f".json.{os.getpid()}.tmp")
        tmp.write_text(json.dumps({"shape": shape is not None, "value": v, "pair": pair}))
        tmp.replace(f_val)
    _MEMO[key] = out
    return out


def file_hash(path: str) -> str:
    """a short content hash of a file, for memo keys"""
    return _key(str(path))
