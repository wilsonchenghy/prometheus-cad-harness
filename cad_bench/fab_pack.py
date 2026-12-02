"""
A manufacturing pack from a program: what to send to the printer, the laser / CNC cutter and the shop.

    python -m cad_bench.fab_pack prog.py out_dir/

Writes
- print/<part>.stl            one per distinct printed part (PROCESS "print", the default), with its quantity: copies
                              of one shape (eight corner bumpers, mirrored or not) are one file, "x 8"
- cut/<part>.dxf              one per distinct flat part (PROCESS "sheet", "laser", "waterjet", "cnc2", "wood"): the outline
                              and every hole on its plane, in mm, with the stock thickness in the BOM
- make/<part>.step            one per distinct part made by a shop from its model (cnc3, turned, cast, a part
                              too thick or not flat to cut from sheet): STEP, with its quantity
- assembly.step.xz            the whole model, every part named (xz-compressed; a board's copper films left out)
- bom.csv                     every line: what, how many, process / material, the program's description and source
                              (BOM = {"glob": ("description", "source / MPN")}, fnmatch on part names), quantities
                              counted from the parts themselves; the designed boards' own BOMs follow (PCBS)
- README.md                   the index
A flat part is recognised by its thinnest bounding direction: its section halfway through that thickness is the
outline cut; parts thicker than ``MAX_SHEET_MM`` or not flat (the section differs from the projection) are flagged.
"""

from __future__ import annotations

import contextlib
import csv
import fnmatch
import io
import json
import math
import re
from typing import Optional
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))

SHEET = ("sheet", "laser", "waterjet", "cnc2", "plasma", "wood")
MAX_SHEET_MM = 12.0           # a laser / waterjet / plasma sheet
MAX_ROUTER_MM = 40.0          # a router's stock (cnc2, wood: 18 mm plywood was refused as "thicker than 12 mm")


def _program(prog: str) -> dict:
    ns: dict = {"__name__": "program"}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(Path(prog).read_text(), prog, "exec"), ns)
    return ns


def _signature(shape) -> tuple:
    """same shape up to placement and mirroring: volume, area, sorted principal extents"""
    import numpy as np
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, g)
    M = g.MatrixOfInertia()
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    ev = sorted(np.linalg.eigvalsh(I) / max(g.Mass(), 1e-9))
    sig = lambda v: float(f"{float(v):.4g}")           # 4 significant figures: mirrored copies differ in the noise
    return (sig(shape.volume), sig(shape.area)) + tuple(sig(v) for v in ev)


def _family(name: str) -> str:
    """screw_corner_ppp_x -> screw_corner, insert_wheel_x_3 -> insert_wheel: a part's kind without its index"""
    toks = name.split("_")
    while len(toks) > 1 and (re.fullmatch(r"\d+|[xyz]|[pn]{1,3}|[lr]|[pn][xyz]|[a-z]\d*", toks[-1]) or toks[-1] in
                             ("left", "right", "top", "bottom", "front", "rear")):
        toks = toks[:-1]
    return "_".join(toks)


def _flat_outline(shape, max_t: float = MAX_SHEET_MM, stock: Optional[float] = None):
    """(the part laid flat with its thin direction along Z and z = 0 at mid-thickness, thickness mm) or None.
    ``stock``: the sheet's thickness (from its material, "birch plywood 18 mm"): the face whose thickness matches it is
    the sheet face (a slim part's largest face is its cut edge: an 8 x 18 x 68 wedge from 18 mm ply came out as 8 mm
    stock with a wrong outline); without it, the largest face."""
    import build123d as bd
    import numpy as np
    faces = sorted(shape.faces(), key=lambda f: f.area, reverse=True)
    if not faces:
        return None

    def laid(f):
        pl = bd.Plane(origin=f.center(), z_dir=f.normal_at())
        flat_ = pl.to_local_coords(shape)
        bb_ = flat_.bounding_box()
        return flat_, bb_, bb_.max.Z - bb_.min.Z
    flat, bb, t = laid(faces[0])
    if stock is not None and abs(t - stock) > 0.3:
        for f in faces[1:12]:
            try:
                if f.geom_type != bd.GeomType.PLANE:
                    continue
                cand = laid(f)
            except Exception:
                continue
            if abs(cand[2] - stock) <= 0.3:
                flat, bb, t = cand
                break
    if t > max_t:
        return None
    mid = bd.Pos(0, 0, -(bb.min.Z + bb.max.Z) / 2) * flat
    return mid, t


def _export_dxf(shape, path: Path, max_t: float = MAX_SHEET_MM, stock: Optional[float] = None):
    """the outline and holes at mid-thickness, as closed polylines in a DXF (R2010, mm)"""
    import build123d as bd
    r = _flat_outline(shape, max_t, stock)
    if r is None:
        return None
    mid, t = r
    faces = [f for f in mid.faces() if abs(f.normal_at().Z) > 0.999 and f.center().Z > 0]
    if not faces:
        return None
    top = max(faces, key=lambda f: f.area)
    top = bd.Pos(0, 0, -top.center().Z) * top
    exp = bd.ExportDXF(unit=bd.Unit.MM)
    exp.add_layer("CUT")
    exp.add_shape(top.wires(), layer="CUT")
    exp.write(str(path))
    bb = top.bounding_box()
    return {"thickness_mm": round(t, 2), "size_mm": [round(bb.max.X - bb.min.X, 1), round(bb.max.Y - bb.min.Y, 1)],
            "holes": len(top.inner_wires()), "area_cm2": round(top.area / 100.0, 1)}


def pack(prog: str, out: str) -> dict:
    import build123d as bd
    out_p = Path(out)
    (out_p / "print").mkdir(parents=True, exist_ok=True)
    (out_p / "cut").mkdir(parents=True, exist_ok=True)
    ns = _program(prog)
    parts = dict(ns.get("parts") or {})
    try:
        from boards import apply_catalogue
        apply_catalogue(ns, list(parts.items()))
    except Exception:
        pass
    process = {str(k): str(v).lower() for k, v in (ns.get("PROCESS") or {}).items()}
    materials = {str(k): str(v) for k, v in (ns.get("MATERIALS") or {}).items()}
    bought = set(str(x) for x in (ns.get("PURCHASED") or []))
    from boards import wire_parts
    wires = wire_parts(ns, parts)                    # cut to length from a reel: a BOM line each, never printed
    films = set()
    for b in (ns.get("PCBS") or {}).values():
        films |= {n for n in parts if n.startswith(getattr(b, "name", "?") + "_")}
    bom_decl = dict(ns.get("BOM") or {})
    rows, made, problems = [], {}, []
    # designed parts: grouped by shape
    for name, shp in parts.items():
        if name in bought or name in films or name in wires:
            continue
        proc = process.get(name, "print")              # every designed part gets a file: print STL, cut DXF, or
        sig = (proc, materials.get(name, ""), _signature(shp))   # a STEP for the shop (cnc3, turned, cast, a wood part
        made.setdefault(sig, []).append(name)                    # that is not flat: they were dropped without a word)
    for (proc, mat, _), names in made.items():
        first = names[0]
        fam = _family(first)
        if proc.startswith("print"):
            f = out_p / "print" / f"{first}.stl"
            bd.export_stl(parts[first], str(f), tolerance=0.02, angular_tolerance=0.1)
            rows.append({"item": fam, "file": f"print/{f.name}", "qty": len(names), "process": "3D print",
                         "material": mat or "PETG", "parts": " ".join(names), "notes": ""})
        else:
            router = proc.startswith(("cnc2", "wood"))
            info = None
            if proc.startswith(SHEET):
                f = out_p / "cut" / f"{first}.dxf"
                try:
                    st_ = re.search(r"(\d+(?:\.\d+)?)\s*mm", mat or "")       # the stock the material names
                    info = _export_dxf(parts[first], f, MAX_ROUTER_MM if router else MAX_SHEET_MM,
                                       float(st_.group(1)) if st_ else None)
                except Exception as e:
                    problems.append(f"{first}: no DXF ({type(e).__name__}: {e})")
                if info is None and not router:
                    problems.append(f"{first}: PROCESS {proc} but not a flat part (thicker than {MAX_SHEET_MM} mm or no "
                                    f"planar outline): make it a print / cnc part or flatten it")
                    continue
            if info is not None:
                thick = f"{info['thickness_mm']:g} mm"           # (not twice: "steel S235 2 mm 2 mm")
                rows.append({"item": fam, "file": f"cut/{f.name}", "qty": len(names), "process": f"{proc} cut",
                             "material": mat if re.search(r"\b" + re.escape(f"{info['thickness_mm']:g}") + r"\s*mm", mat)
                             else f"{mat} {thick}".strip(), "parts": " ".join(names),
                             "notes": f"{info['size_mm'][0]:g} x {info['size_mm'][1]:g} mm, {info['holes']} holes"})
                continue
            (out_p / "make").mkdir(parents=True, exist_ok=True)   # machined, turned, cast, carved: the shop's STEP
            f = out_p / "make" / f"{first}.step"
            from occ_runner import _export_step                # (build123d's export_step fails on a part that has a
            if not _export_step(parts[first], str(f)):         #  parent: result = Compound(children=parts) does that)
                problems.append(f"{first}: could not write its STEP file")
                continue
            b = parts[first].bounding_box()
            rows.append({"item": fam, "file": f"make/{f.name}", "qty": len(names), "process": proc, "material": mat,
                         "parts": " ".join(names), "notes": f"{b.size.X:.0f} x {b.size.Y:.0f} x {b.size.Z:.0f} mm"})
    # bought parts: grouped by family, described by BOM
    fams = {}
    for name in parts:
        if name in bought and name not in films and name not in wires:   # (a wire listed as bought is still a
            fams.setdefault(_family(name), []).append(name)              #  wire: a reel row, not a bought part)
    for fam, names in sorted(fams.items()):
        desc, src = "", ""
        for pat, v in bom_decl.items():
            if any(fnmatch.fnmatch(n, pat) for n in names):
                desc, src = (v if isinstance(v, (list, tuple)) else (v, ""))[:2]
                break
        if not desc:
            lab = getattr(parts[names[0]], "label", "") or ""
            desc = lab.replace("board:", "catalogue: ") if lab.startswith("board:") else ""
        if not desc:
            problems.append(f"bought part '{fam}' has no BOM description: add it to BOM")
        rows.append({"item": fam, "file": "", "qty": len(names), "process": "buy",
                     "material": materials.get(names[0], ""), "parts": " ".join(names), "notes": desc,
                     "source": src})
    reels: dict = {}                                 # one row per gauge, the leads' lengths summed (a hexapod's 134-row
    for name, w in wires.items():                    # BOM was one row per lead: wire is bought by the reel)
        reels.setdefault(str(w.get("gauge") or "wire"), []).append((name, w.get("length_mm")))
    for gauge, leads in sorted(reels.items()):
        known = [mm for _, mm in leads if mm]
        rows.append({"item": f"wire {gauge}", "file": "", "qty": len(leads), "process": "wire, cut to length",
                     "material": "", "parts": " ".join(n for n, _ in leads),
                     "notes": (f"{sum(known):.0f} mm in all" + (f" ({len(leads) - len(known)} lead(s) unmeasured)"
                                                               if len(known) < len(leads) else "")) if known else "",
                     "source": ""})
    for pat, v in bom_decl.items():                  # BOM lines with no part (glue, solder, a fuse in its holder)
        if not any(fnmatch.fnmatch(n, pat) for n in parts) and not pat.startswith("*"):
            qty, desc, src = (v if len(v) == 3 else (1,) + tuple(v)) if isinstance(v, (list, tuple)) else (1, v, "")
            if isinstance(qty, (int, float)) and not any(fnmatch.fnmatch(n, pat) for n in parts):
                rows.append({"item": pat, "file": "", "qty": qty, "process": "buy", "material": "", "parts": "",
                             "notes": desc, "source": src})
    with open(out_p / "bom.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["item", "qty", "process", "material", "file", "notes", "source", "parts"])
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in w.fieldnames})
        for bn, b in (ns.get("PCBS") or {}).items():   # the designed boards' components
            w.writerow({"item": f"--- board {getattr(b, 'name', bn)} (gerbers + its own BOM) ---"})
            for r in b.bom():
                w.writerow({"item": " ".join(r["refs"]), "qty": r["qty"], "process": "buy (board)", "material": "",
                            "file": "", "notes": f"{r['value']}  {r['footprint']}", "source": r["mpn"]})
    try:                                             # (a board's copper films stay out: the Gerbers carry them, and
        keep = {n: s_ for n, s_ in parts.items()      # with every via they were 200 MB of STEP)
                if not any(n.startswith(f"{getattr(b, 'name', '?')}_{t}") for b in (ns.get("PCBS") or {}).values()
                           for t in ("copper", "pads"))}
        asm = bd.Compound(children=list(keep.values()))
        for (n_, s_), c in zip(keep.items(), asm.children):
            c.label = n_
        bd.export_step(asm, str(out_p / "assembly.step"))
        import lzma
        (out_p / "assembly.step.xz").write_bytes(lzma.compress((out_p / "assembly.step").read_bytes(), preset=6))
        (out_p / "assembly.step").unlink()
    except Exception as e:
        problems.append(f"assembly STEP: {e}")
    lines = [f"# Manufacturing pack: {Path(prog).stem}", "", "Generated by `python -m cad_bench.fab_pack`; do not edit.",
             "", "| item | qty | process | material | file | notes |", "|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['item']} | {r['qty']} | {r['process']} | {r['material']} | {r['file']} | {r['notes']} |")
    if problems:
        lines += ["", "## Problems", ""] + [f"- {p}" for p in problems]
    (out_p / "README.md").write_text("\n".join(lines) + "\n")
    return {"rows": len(rows), "printed": sum(r["qty"] for r in rows if r["process"] == "3D print"),
            "cut": sum(r["qty"] for r in rows if r["process"].endswith("cut")),
            "made": sum(r["qty"] for r in rows if str(r["file"]).startswith("make/")), "problems": problems}


def main(argv=None) -> int:
    a = (argv or sys.argv[1:])
    print(json.dumps(pack(a[0], a[1]), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
