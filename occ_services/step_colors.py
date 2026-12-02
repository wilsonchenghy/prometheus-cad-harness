"""Faces of a STEP file grouped by their colour, for renders: KiCad and FreeCAD library models colour each face (black
epoxy, tinned leads, a cream connector housing, a silver shield can), which a plain import keeps only per solid.

    groups = colored_faces("model.step")       # [(build123d Compound of faces, (r, g, b) 0..1), ...]
"""
from __future__ import annotations

from functools import lru_cache
from typing import List, Tuple

DEFAULT = (0.55, 0.56, 0.58)


@lru_cache(maxsize=256)
def colored_faces(path: str) -> List[Tuple[object, Tuple[float, float, float]]]:
    import build123d as bd
    from OCP.BRep import BRep_Builder
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_Label
    try:
        from OCP.TDF import TDF_LabelSequence
    except ImportError:                                    # OCP 8 moved it to the generic collections
        from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS_Compound
    from OCP.XCAFDoc import XCAFDoc_ColorCurv, XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("step"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    rd.SetNameMode(True)
    if rd.ReadFile(str(path)) != 1 or not rd.Transfer(doc):
        return []
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def color_of(obj):
        c = Quantity_Color()
        for t in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv):
            try:
                if ct.GetColor(obj, t, c):
                    return (c.Red(), c.Green(), c.Blue())
            except Exception:
                pass
        return None

    groups = {}

    def add(face, loc, rgb):
        key = tuple(round(v, 3) for v in rgb)
        groups.setdefault(key, []).append(face.Moved(loc) if not loc.IsIdentity() else face)

    def walk(label, loc, inherited):
        rgb = color_of(label) or inherited
        if st.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            st.GetComponents_s(label, comps, False)
            for i in range(1, comps.Length() + 1):
                comp = comps.Value(i)
                ref = TDF_Label()
                st.GetReferredShape_s(comp, ref)
                crgb = color_of(comp) or rgb
                walk(ref, loc.Multiplied(st.GetLocation_s(comp)), crgb)
            return
        shape = st.GetShape_s(label)
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            f = exp.Current()
            frgb = color_of(f) or rgb
            if frgb is None:                                   # a sub-shape label may hold it
                sub = TDF_Label()
                if st.FindSubShape(label, f, sub):
                    frgb = color_of(sub)
            add(f, loc, frgb or DEFAULT)
            exp.Next()

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), None)
    out = []
    for rgb, faces in groups.items():
        comp = TopoDS_Compound()
        b = BRep_Builder()
        b.MakeCompound(comp)
        for f in faces:
            b.Add(comp, f)
        out.append((bd.Compound(comp), rgb))
    return out
