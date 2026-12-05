"""Drawn bought parts look like the product: each part's solids carry their real colours (black can, silver flange,
yellow XT30, copper windings ...), the look tier and its GLB show those colours without COLORS naming the part, the
SolidCraft catalogue and a design's inserted bodies get them too, and each part builds in milliseconds once drawn."""
import json
import os
import subprocess
import sys
import time

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "occ_services"))
sys.path.insert(0, ROOT)
bd = pytest.importorskip("build123d")
import pcad  # noqa: E402

PARTS = {      # name: (builder, at least this many colours)
    **{code.lower().replace("-", "_"): ((lambda s=s: pcad.qdd_actuator(s)), 3) for code, s in pcad.QDD.items()},
    "nema17": (lambda: pcad.nema17(), 4), "fpv_2207": (lambda: pcad.fpv_motor("2207"), 4),
    "fpv_1103": (lambda: pcad.fpv_motor("1103"), 4), "gl30_stator": (lambda: pcad.gl30("stator"), 2),
    "gl30_rotor": (lambda: pcad.gl30("rotor"), 1), "n20": (lambda: pcad.n20_gearmotor(), 3),
}


def _hex(c):
    return "#%02x%02x%02x" % tuple(int(round(255 * v)) for v in c)


@pytest.mark.parametrize("name", list(PARTS))
def test_every_solid_of_a_drawn_bought_part_has_its_colour_and_builds_fast(name):
    fn, n_col = PARTS[name]
    p = fn()
    assert p.is_valid, name
    sc = pcad.solid_colors(p)
    assert sc and all(c is not None for _, c in sc), name                  # no solid left grey
    assert len({_hex(c) for _, c in sc}) >= n_col, (name, {_hex(c) for _, c in sc})
    placed = bd.Pos(40, -7, 3) * bd.Rot(20, 0, 75) * p                     # matched by geometry wherever it is placed
    assert [_hex(c) for _, c in pcad.solid_colors(placed)] == [_hex(c) for _, c in sc]
    t = time.perf_counter()
    q = fn()
    assert time.perf_counter() - t < 0.2, name                             # (cached: memory, and disk across runs)
    assert abs(q.volume - p.volume) < 1e-6 * max(1.0, p.volume)


def test_qdd_reads_as_the_product():
    """black can, silver flange, steel cover screws, a label, a yellow XT30 and a white JST on the AK70-10; the
    RMD-X6's green screw-terminal block; the GO-M8010-6 in aluminium"""
    cols = {_hex(c) for _, c in pcad.solid_colors(pcad.ak70_10())}
    assert {pcad.AK70_10["colors"]["housing"], pcad.AK70_10["colors"]["flange"], pcad.C_STEEL, pcad.C_LABEL,
            pcad.C_XT30, pcad.C_JST} <= cols
    assert pcad.C_TERMINAL in {_hex(c) for _, c in pcad.solid_colors(pcad.rmd_x6())}
    assert pcad.GO_M8010_6["colors"]["housing"] in {_hex(c) for _, c in pcad.solid_colors(pcad.go_m8010_6())}


def test_rc_wheel_rim_and_tyre_carry_their_colours():
    w = pcad.rc_wheel()
    assert _hex(tuple(w["rim"].color)[:3]) == "#d9dadc" and _hex(tuple(w["tire"].color)[:3]) == "#1d1e21"


def test_solidcraft_catalogue_and_design_insert_get_each_solids_colour():
    from cad_bench import sc_library
    cat = sc_library.catalogue()
    for key, n in (("nema17_40", 4), ("fpv_2207", 4), ("n20", 3), ("rc_wheel_65", 2), ("ak70_10", 5)):
        groups = sc_library._groups(cat[key][1](), cat[key][2])
        assert len({c for _, c in groups}) >= n, (key, groups)
    import scdesign
    hexes = scdesign._solid_colors(pcad.nema17())
    assert hexes and len(hexes) == len(pcad.nema17().solids()) and pcad.C_JST in hexes


def test_look_tier_shows_a_bought_parts_own_colours(tmp_path):
    """no COLORS entry: the look's GLB holds the part's own colours, not the neutral grey"""
    prog = tmp_path / "p.py"
    prog.write_text("import sys\nsys.path.insert(0, %r)\nimport pcad\nparts = {'knee_motor': pcad.ak80_9()}\n"
                    "from build123d import Compound\nresult = Compound(children=list(parts.values()))\n"
                    % os.path.join(ROOT, "occ_services"))
    r = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(tmp_path / "out"), "--look",
                        "--size=120", "--views=iso"], cwd=ROOT, capture_output=True, text=True,
                       env={**os.environ, "STUDIO_WARM": "0"})
    assert r.returncode == 4, r.stderr[-2000:]
    assert json.loads(r.stdout)["ok"]
    import trimesh
    sc = trimesh.load(str(tmp_path / "out" / "look.glb"))
    cols = set()
    for g in sc.geometry.values():
        fc = g.visual.to_color().face_colors if hasattr(g.visual, "to_color") else g.visual.face_colors
        cols |= {"#%02x%02x%02x" % tuple(int(v) for v in c[:3]) for c in fc}
    assert {pcad.AK80_9["colors"]["housing"], pcad.AK80_9["colors"]["flange"], pcad.C_XT30} <= cols, cols
