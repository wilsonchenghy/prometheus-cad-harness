"""
Drawing package for a multi-part design: the engineering drawings a workshop would get.

    python -m cad_bench.drawing_set cad_bench/projects/humanoid_arm_7dof.py out_dir [title]

Writes to out_dir:
  - an assembly sheet for the whole design, one for each bench sub-assembly declared in ASSEMBLY (a nested list), and
    one for each named group in ASSEMBLY_SHEETS = {"gripper": [part names]} if the program declares it: views, a
    numbered balloon per item and a parts list (bought parts marked);
  - one dimensioned part sheet per unique printed part (identical parts share a sheet with their quantity; mirror
    pairs are noted), with the material from MATERIALS;
  - drawings.pdf, all sheets in order (assemblies first), and index.json.
"""

from __future__ import annotations

import json
import os
import re
import sys
import time
from pathlib import Path
from typing import Dict, List

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from occ_services.part_drawing import assembly_drawing, part_drawing  # noqa: E402

DEFAULT_MATERIAL = "PETG / PLA, 100% walls 4"


def _key(shape):
    """Orientation-free identity of a part: volume, surface area and sorted envelope (mirror pairs share it)."""
    bb = shape.bounding_box()
    return (round(shape.volume, 0), round(shape.area, 0), tuple(sorted(round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z))))


def _sheet_job(job):
    """One sheet (runs in a worker process): ("asm", items, name, stem, kwargs) or ("part", shape, label, stem, kwargs)."""
    kind, obj, name, stem, kw = job
    if kind == "asm":
        return assembly_drawing(obj, name, stem, **kw)
    return part_drawing(obj, name, stem, **kw)


def _run_jobs(jobs):
    """Sheets in parallel (spawned processes: OCC is not fork-safe), in order; serial when that is not possible."""
    import os
    n = os.cpu_count() or 1                      # (the memory check below sets the real count)
    try:                                         # each worker holds an OCC kernel + the shapes: ~1.5 GB headroom each
        import psutil
        n = min(n, max(1, int(psutil.virtual_memory().available / 1.5e9)))
    except Exception:
        pass
    n = int(os.environ.get("PROMETHEUS_DRAWING_WORKERS", n))
    if n > 1 and len(jobs) > 1:
        try:
            import multiprocessing as mp
            from concurrent.futures import ProcessPoolExecutor
            # biggest jobs first so the pool stays busy; results come back in the original order
            import build123d as bd

            def plain(x):                        # geometry only: colours / labels do not pickle
                return bd.Shape.cast(x.wrapped)
            pj = []
            for kind, obj, name, stem, kw in jobs:
                if kind == "asm":
                    obj = [{**it, "shapes": [plain(z) for z in it["shapes"]]} for it in obj]
                else:
                    obj = plain(obj)
                pj.append((kind, obj, name, stem, kw))
            with ProcessPoolExecutor(max_workers=min(n, len(jobs)), mp_context=mp.get_context("spawn")) as ex:
                futs = [ex.submit(_sheet_job, j) for j in pj]
                return [f.result() for f in futs]
        except Exception as e:
            print(f"[drawing_set] parallel sheets failed ({e}); drawing them one by one", flush=True)
    return [_sheet_job(j) for j in jobs]


def _safe(n: str) -> str:
    return re.sub(r"[^A-Za-z0-9_-]", "_", n)[:60]


def build_set(prog: str, out: Path, title: str = "") -> Dict:
    src = os.environ.get("STUDIO_PROGRAM_FILE") or prog  # (a viewer's copy: __file__ and sibling imports from the source)
    sys.path.insert(0, str(Path(src).resolve().parent))
    g = {"__name__": "__drawing__", "__file__": src}
    exec(compile(Path(prog).read_text(), src, "exec"), g)
    parts: Dict = dict(g.get("parts") or {})
    # wires are cut to length and catalogue parts bought: listed on the assembly sheet, not drawn
    from boards import apply_catalogue, wire_parts
    apply_catalogue(g, list(parts.items()))                  # catalogue parts (battery, ESC, ...) are bought
    wires = set(wire_parts(g, parts))
    bought = set(g.get("PURCHASED") or []) | wires
    materials = dict(g.get("MATERIALS") or {})
    sheet_notes = dict(g.get("DRAWING_NOTES") or {})        # {part: "note" | [notes]}: gear data, fits, finishes
    order = list(g.get("ASSEMBLY") or [])
    title = title or Path(prog).stem
    out.mkdir(parents=True, exist_ok=True)
    date = time.strftime("%Y-%m-%d")

    # unique items, in build order where declared (flattened), then the rest
    def _flat(es):
        return [n for e in es for n in (_flat(e) if isinstance(e, (list, tuple)) else [e])]
    flat = _flat(order)
    names = [n for n in flat if n in parts] + [n for n in parts if n not in flat]
    groups: Dict = {}
    for n in names:
        groups.setdefault((n in bought, _key(parts[n])), []).append(n)

    def source(n):
        return "wire, cut to length" if n in wires else "bought" if n in bought else materials.get(n, "PETG / PLA")

    def items_for(sel: List[str]) -> List[Dict]:
        rows, seen = [], {}
        for n in sel:
            k = (n in bought, _key(parts[n]))
            base = groups[k][0]
            mirror = any(("left" in m) for m in groups[k]) and any(("right" in m) for m in groups[k])
            label = base if not mirror else n                         # mirror pairs stay separate items
            if label in seen:
                seen[label]["qty"] += 1
                seen[label]["shapes"].append(parts[n])
                continue
            if len(groups[k]) > 1 and not mirror:                      # servo_1..7 -> servo; hubs -> both names
                stems = list(dict.fromkeys(re.sub(r"_\d+$", "", m) for m in groups[k]))
                nm = " / ".join(stems[:2])
            else:
                nm = label
            row = {"item": len(rows) + 1, "name": nm, "qty": 1, "source": source(n), "shapes": [parts[n]]}
            rows.append(row)
            seen[label] = row
        return rows

    sheets = []
    # assembly sheets: whole design, bench sub-assemblies, named groups
    asm = [(f"{title}: assembly", names)]
    for j, e in enumerate([e for e in order if isinstance(e, (list, tuple))], start=1):
        asm.append((f"{title}: bench sub-assembly {j}", [n for n in _flat(e) if n in parts]))
    for gname, sel in dict(g.get("ASSEMBLY_SHEETS") or {}).items():
        asm.append((f"{title}: {gname}", [n for n in sel if n in parts]))
    jobs, meta = [], []
    for i, (aname, sel) in enumerate(asm):
        stem = out / f"A{i:02d}_{_safe(aname.split(': ', 1)[-1])}"
        jobs.append(("asm", items_for(sel), aname, stem,
                     {"date": date, "note": "Balloons point at each item; bought parts in grey in the list."}))
        meta.append(("asm", aname, None, None))

    # part sheets: one per unique printed part
    n_sheet = 0
    for (is_bought, _), members in groups.items():
        if is_bought:
            continue
        n_sheet += 1
        base = members[0]
        mirror = any("left" in m for m in members) and any("right" in m for m in members)
        note = (f"Qty {len(members)}: {', '.join(members)}" + (" (mirror images: print one mirrored)" if mirror else "")
                if len(members) > 1 else "")
        stem = out / f"P{n_sheet:02d}_{_safe(base)}"
        label = base if len(members) == 1 else " / ".join(list(dict.fromkeys(re.sub(r"_\d+$", "", m) for m in members))[:2]) + f" (x{len(members)})"
        extra = sheet_notes.get(base, [])
        extra = [extra] if isinstance(extra, str) else list(extra)
        jobs.append(("part", parts[base], label, stem,
                     {"material": materials.get(base, DEFAULT_MATERIAL), "part_no": f"P{n_sheet:02d}", "date": date,
                      "note": ([note] if note else []) + [str(x) for x in extra]}))
        meta.append(("part", base, members, None))

    for (kind, nm, members, _), info in zip(meta, _run_jobs(jobs)):
        if kind == "asm":
            sheets.append({"kind": "assembly", "name": nm, **{k: v for k, v in info.items() if k in ("png", "pdf", "size", "items")}})
            print("assembly", nm, info.get("size"), flush=True)
        else:
            sheets.append({"kind": "part", "name": nm, "qty": len(members), "material": materials.get(nm, DEFAULT_MATERIAL),
                           "png": info.get("png"), "pdf": info.get("pdf"),
                           "size": info.get("size"), "form": (info.get("form") or {}).get("notes")})
            print("part", nm, len(members), info.get("size"), (info.get("form") or {}).get("notes"), flush=True)

    # one PDF, assemblies first: the vector sheets merged (pypdf), or raster pages from the PNGs without it
    pdfs = [s["pdf"] for s in sheets if s.get("pdf")]
    try:
        from pypdf import PdfWriter
        w = PdfWriter()
        for f in pdfs:
            w.append(f)
        with open(out / "drawings.pdf", "wb") as fh:
            w.write(fh)
    except ImportError:
        from PIL import Image
        pages = [Image.open(s["png"]).convert("RGB") for s in sheets if s.get("png")]
        if pages:
            pages[0].save(out / "drawings.pdf", save_all=True, append_images=pages[1:], resolution=200.0)
    index = {"title": title, "sheets": sheets, "pdf": str(out / "drawings.pdf")}
    def _size(sh):
        bb = sh.bounding_box()
        return sorted((round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)), reverse=True)
    index["parts_list"] = [{**{k: r[k] for k in ("item", "name", "qty", "source")}, "size": _size(r["shapes"][0])}
                           for r in items_for(names)]
    (out / "index.json").write_text(json.dumps(index, indent=1))
    return index


if __name__ == "__main__":
    idx = build_set(sys.argv[1], Path(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else "")
    print(f"{len(idx['sheets'])} sheets -> {idx['pdf']}")
