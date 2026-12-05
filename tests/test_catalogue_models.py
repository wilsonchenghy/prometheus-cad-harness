"""Every catalogue part with a real model (boards.detail) sits in its entry's frame: the model's PCB within 0.3 mm of the
entry's "pcb" outline (or "step_tol", where the model's board differs from the maker's drawing; a part drawn to the maker's
drawing, "drawn" (drawn_parts.py): within 0.1 mm), and its connectors over the entry's blocks. Models are fetched once into the parts cache; an
entry whose model cannot be fetched (offline) is skipped. `python tests/test_catalogue_models.py [model ...]` prints the
comparison."""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import boards  # noqa: E402

MODELS = [m for m, c in boards.CATALOG.items()
          if c.get("kicad_step") or c.get("maker_step") or c.get("drawn")
          or (c.get("step") and c.get("step_offset") is not None)]


def compare(model):
    """(pcb (lo, hi) of the model or None, [(block, cover, top difference)]) for a catalogue entry's detail();
    cover: the share of the block's footprint spanned by the model's faces inside it (grown 1.5 mm)"""
    c = boards.info(model)
    det = boards.detail(model)
    if det is None:
        return None
    boxes = [k.bounding_box() for k in (det.children or det.solids())]
    pcb = None
    if c.get("pcb"):
        L, W, T = c["pcb"]
        big = [f.bounding_box() for f in det.faces() if f.area > 0.4 * L * W]
        big = [b for b in big if b.size.Z < 0.01] or [det.bounding_box()]   # (the board's top and bottom; a body:
        pcb = ((min(b.min.X for b in big), min(b.min.Y for b in big), min(b.min.Z for b in big)),   # all of it)
               (max(b.max.X for b in big), max(b.max.Y for b in big), max(b.max.Z for b in big)))
    elif c.get("size") or c.get("body"):              # a part with no PCB: its body above z = 0 (pins below)
        H = (c.get("size") or c.get("body"))[2]          # (what stands on the body, a shaft: not the body)
        up = [b for b in boxes if b.max.Z > 0.05 and b.min.Z < H - 0.05]
        pcb = ((min(b.min.X for b in up), min(b.min.Y for b in up), 0.0),
               (max(b.max.X for b in up), max(b.max.Y for b in up), max(b.max.Z for b in up)))
        return pcb, []
    T = c["pcb"][2] if c.get("pcb") else 0.0
    faces = [f.bounding_box() for f in det.faces()]
    faces = [b for b in faces if b.max.Z > T + 0.2]       # (above the board: its parts, not the PCB or the pins)
    out = []
    for name, lo, hi in c.get("blocks", ()):
        if hi[2] <= 0.0 or "pins" in name:             # (pins and parts under the board: not compared)
            continue
        g = 1.5
        ins = [b for b in faces if b.min.X >= lo[0] - g and b.max.X <= hi[0] + g and b.min.Y >= lo[1] - g
               and b.max.Y <= hi[1] + g and b.min.Z >= lo[2] - g]
        if not ins:
            out.append((name, 0.0, None))
            continue
        x0, x1 = max(lo[0], min(b.min.X for b in ins)), min(hi[0], max(b.max.X for b in ins))
        y0, y1 = max(lo[1], min(b.min.Y for b in ins)), min(hi[1], max(b.max.Y for b in ins))
        cover = max(0.0, x1 - x0) * max(0.0, y1 - y0) / ((hi[0] - lo[0]) * (hi[1] - lo[1]))
        out.append((name, cover, max(b.max.Z for b in ins) - hi[2]))
    return pcb, out


@pytest.mark.parametrize("model", MODELS)
def test_model_in_catalogue_frame(model):
    got = compare(model)
    if got is None:
        pytest.skip(f"{model}: model not fetched (offline?)")
    pcb, blocks = got
    c = boards.info(model)
    dims = c.get("pcb") or c.get("size") or c.get("body")
    if dims:
        L, W, T = dims
        assert pcb is not None, f"{model}: no PCB-like solid in its model"
        want = ((0, 0, 0), (L, W, T))
        err = max(abs(a - b) for p, q in zip(pcb, want) for a, b in zip(p, q))
        assert err <= (0.1 if c.get("drawn") else c.get("step_tol", 0.3)), f"{model}: model PCB {pcb} vs entry {want} ({err:.2f} mm)"
    bad = [(n, round(cv, 2)) for n, cv, _ in blocks if cv < 0.5]
    assert not bad, f"{model}: blocks the model does not fill: {bad}"


@pytest.mark.parametrize("model", [m for m, c in boards.CATALOG.items() if c.get("drawn")])
def test_drawn_part_is_light_and_coloured(model):
    """a drawn part stays small for the viewer's GLB (< 300 solids) and every solid has its own colour"""
    det = boards.detail(model)
    kids = list(det.children)
    assert 0 < len(kids) < 300 and len(det.solids()) < 300, len(kids)
    assert all(k.color is not None for k in kids)


@pytest.mark.parametrize("model,cooling", [(m, k) for m, c in boards.CATALOG.items()
                                           for k in (c.get("drawn_cooling") or {})])
def test_drawn_cooler_fills_its_envelope(model, cooling):
    """board(model, cooling)'s drawn cooler (drawn_cooling): light, coloured, inside the cooling envelope the checks use
    (0.3 mm; the push pins' shafts go through the PCB) and reaching its top"""
    import build123d as bd
    from drawn_parts import drawn
    det = drawn(boards.info(model)["drawn_cooling"][cooling])
    kids = list(det.children)
    assert 0 < len(kids) < 300 and all(k.color is not None for k in kids)
    env = boards.info(model)["cooling"][cooling]
    for k in kids:
        b = k.bounding_box()
        if b.min.Z < 3.0:                                  # (a push pin's shaft and barb)
            continue
        assert any(all(lo[i] - 0.3 <= (b.min.X, b.min.Y, b.min.Z)[i] and (b.max.X, b.max.Y, b.max.Z)[i] <= hi[i] + 0.3
                       for i in range(3)) for _, lo, hi in env), f"{cooling}: a solid {b.min}..{b.max} outside its envelope"
    top = max(hi[2] for _, lo, hi in env)
    assert abs(bd.Compound(kids).bounding_box().max.Z - top) < 0.3
    full = boards.detail(model, cooling)
    if full is not None:                                  # (the board's real model plus the cooler, for the eye)
        assert len(full.children) >= len(kids) + 1


def test_rpi5_led_and_button_at_the_board_edge():
    """the Pi 5's status LED and power button (from its STEP, = the mechanical drawing's 13.3 / 18.4) face out of the
    x = 0 edge, so a case puts its light pipe and plunger in that wall"""
    c = boards.info("rpi5")
    (_, (lx, ly, lz), ld), = c["leds"]
    (_, (bx, by, bz), bd_), = c["buttons"]
    assert ld == bd_ == (-1, 0, 0) and abs(ly - 13.3) < 0.05 and abs(by - 18.4) < 0.05 and lx < 0.5 and bx < 0
    assert c["pcb"][2] < lz < 3.0 and c["pcb"][2] < bz < 5.0


def test_board_renders_in_its_own_colours(tmp_path, monkeypatch):
    """a catalogue board's GLB (one material per colour) renders in those colours, not one part colour: the Pi 5's
    connectors were green in render.png"""
    import numpy as np
    import trimesh
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from occ_services.printability import load_glb_part
    from occ_services.render_mesh import ColorScene
    a = trimesh.creation.box((10, 10, 1))
    a.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(baseColorFactor=[0, 67, 17, 255]))
    b = trimesh.creation.box((2, 2, 2))
    b.apply_translation((0, 0, 1.5))
    b.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(baseColorFactor=[154, 154, 154, 255]))
    p = tmp_path / "board.glb"
    trimesh.Scene([a, b]).export(str(p))
    monkeypatch.setenv("PROMETHEUS_NO_GLB_CACHE", "1")
    m = load_glb_part(str(p))
    sc = ColorScene([("pi", m)], colors={"pi": (46, 125, 50)})
    cols = {tuple(int(round(v)) for v in r) for r in np.unique(sc.fcol, axis=0)}
    assert len(cols) == 2 and (46, 125, 50) not in cols, cols       # (its two colours, as sRGB; not the part colour)
    assert any(abs(c[1] - 140) <= 2 for c in cols), cols            # (linear 67 -> sRGB 140: the STEP's 0.55 green)


def test_kicad_model_keeps_its_colours_in_the_viewer(tmp_path):
    """a KiCad model's face colours survive the BREP cache and reach the viewer's GLB (one material per colour)"""
    import json
    import struct
    import build123d as bd
    import occ_runner
    if boards.detail("pico") is None:
        pytest.skip("the Pico's KiCad model is not fetchable here")
    out = tmp_path / "p.glb"
    assert occ_runner._export_glb(bd.Pos(5, 0, 0) * boards.board("pico"), str(out), 0.1)
    d = out.read_bytes()
    j = json.loads(d[20:20 + struct.unpack("<I", d[12:16])[0]])
    cols = {tuple(round(v, 2) for v in m["pbrMetallicRoughness"]["baseColorFactor"]) for m in j["materials"]}
    assert len(cols) >= 5, cols


if __name__ == "__main__":
    import time
    for m in sys.argv[1:] or MODELS:
        t = time.time()
        got = compare(m)
        dt = time.time() - t
        if got is None:
            print(f"{m}: no model")
            continue
        pcb, blocks = got
        print(f"{m}  ({dt:.1f} s)  pcb {tuple(tuple(round(v, 2) for v in p) for p in pcb) if pcb else None}  "
              f"entry {boards.info(m).get('pcb') or boards.info(m).get('size') or boards.info(m).get('body')}")
        for n, cv, dz in blocks:
            print(f"    {n:18s} cover {cv:4.2f}  top {'' if dz is None else f'{dz:+.1f}'}")


def test_a_clone_cut_off_part_way_is_not_taken_for_the_library(tmp_path):
    """a worker killed mid-clone leaves .git with objects/ only: vendor_parts._usable says no, so _repo() clones
    again instead of every library part falling back to a drawn box (Dec 5: the SG90s rendered as boxes)"""
    import subprocess
    import vendor_parts
    cut = tmp_path / "cut"
    (cut / ".git" / "objects").mkdir(parents=True)
    assert not vendor_parts._usable(cut)
    ok = tmp_path / "ok"
    subprocess.run(["git", "init", "-q", str(ok)], check=True)
    subprocess.run(["git", "-C", str(ok), "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "--allow-empty",
                    "-m", "x"], check=True)
    assert vendor_parts._usable(ok)
