"""Parity of the modelling helpers: everything pcad draws, drawn in SolidCraft by scdesign's Library methods
(occ_services/sclib.py), each read back through scraft.parts and held against pcad's own part by volume and
bounding box. One design holds every case (one warm session; the whole module builds in well under a minute).
Skipped where solidcraft-cli is not installed."""
import math
import os
import sys
import time

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
sys.path.insert(0, BACKEND)
bd = pytest.importorskip("build123d")
scraft = pytest.importorskip("scraft")
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)

import pcad                                                  # noqa: E402
from build123d import Pos, Box, Cylinder, Align                # noqa: E402
from scdesign import Design                                  # noqa: E402

C_MIN = (Align.CENTER, Align.CENTER, Align.MIN)
EXACT = 2e-3            # the same construction in both kernels: volume and box within 0.2 %
NEAR = 0.05             # SolidCraft's own model of the thing (its gear teeth, its thread, its coil): within 5 %
ROUTE = [(0, 0, 0), (30, 0, 0), (30, 20, 0), (30, 20, 15)]
PLATE = [(0, 0), (40, 0), (40, 25), (20, 30), (0, 25)]


def _box_text(h=1.0):
    return Box(40, 20, 5, align=C_MIN)


# name: (draw in SolidCraft -> body name(s), pcad's part, tolerance)
CASES = {
    "torus": (lambda d: d.torus("torus", 10, 3), lambda: bd.Torus(10, 3), EXACT),
    "cone": (lambda d: d.cone("cone", 8, 12, 3), lambda: bd.Cone(8, 3, 12, align=C_MIN), EXACT),
    "polygon_prism": (lambda d: d.polygon_prism("polygon_prism", 6, 7, 5),
                      lambda: bd.extrude(bd.RegularPolygon(7, 6), 5), EXACT),
    "slot": (lambda d: d.slot("slot", 12, 4, 3), lambda: pcad.slot_cut(12, 4, 3), EXACT),
    "rounded_box": (lambda d: d.rounded_box("rounded_box", 40, 30, 10, 4), lambda: pcad.rounded_box(40, 30, 10, 4), EXACT),
    "rounded_box_all": (lambda d: d.rounded_box("rounded_box_all", 40, 30, 10, 3, vertical_only=False),
                        lambda: pcad.rounded_box(40, 30, 10, 3, vertical_only=False), EXACT),
    "hollow_box": (lambda d: d.hollow_box("hollow_box", 40, 30, 20, 2, corner_radius=3),
                   lambda: pcad.hollow_box(40, 30, 20, 2, corner_radius=3), EXACT),
    "hollow_lid": (lambda d: d.hollow_box("hollow_lid", 40, 30, 8, 2, corner_radius=3, open_bottom=True),
                   lambda: pcad.hollow_box(40, 30, 8, 2, corner_radius=3, open_bottom=True), EXACT),
    "enclosure_base": (lambda d: d.enclosure("enclosure_base", "enclosure_lid", 60, 40, 25)[0],
                       lambda: pcad.enclosure(60, 40, 25)[0], 0.01),
    "enclosure_lid": (lambda d: "enclosure_lid", lambda: pcad.enclosure(60, 40, 25)[1], EXACT),
    "screw_boss": (lambda d: d.screw_boss("screw_boss", 10, "M3"), lambda: pcad.screw_boss(10, "M3"), 0.01),
    "snap_hook": (lambda d: d.snap_hook("snap_hook"), lambda: pcad.snap_hook(), EXACT),
    "vent_slots": (lambda d: d.vent_slots("vent_slots", 4, 12, 2, 4, 3), lambda: pcad.vent_slots(4, 12, 2, 4, 3), EXACT),
    "vent_cut": (lambda d: (d.box("vent_cut", (40, 30, 5), (0, 0, 2.5)), d.vent_slots(None, 4, 12, 2, 4, 2, at=(0, 0, 5), body="vent_cut"))[0],
                 lambda: Box(40, 30, 5, align=C_MIN) - Pos(0, 0, 5) * pcad.vent_slots(4, 12, 2, 4, 2), EXACT),
    "hole": (lambda d: d.hole(d.box("hole", (30, 30, 10), (0, 0, 5)), (5, 5, 10), 4, 6),
             lambda: Box(30, 30, 10, align=C_MIN) - Pos(5, 5, 10) * pcad.hole_cut(4, 6), EXACT),
    "hole_through": (lambda d: d.hole(d.box("hole_through", (30, 30, 10), (0, 0, 5)), (-5, 0, 10), 3.4),
                     lambda: Box(30, 30, 10, align=C_MIN) - Pos(-5, 0, 10) * pcad.hole_cut(3.4, 12), EXACT),
    "counterbore": (lambda d: d.counterbore(d.box("counterbore", (30, 30, 10), (0, 0, 5)), (0, 0, 10), "M3"),
                    lambda: Box(30, 30, 10, align=C_MIN) - Pos(0, 0, 10) * pcad.counterbore_cut("M3", 12), EXACT),
    "countersink": (lambda d: d.countersink(d.box("countersink", (30, 30, 10), (0, 0, 5)), (0, 0, 10), "M4"),
                    lambda: Box(30, 30, 10, align=C_MIN) - Pos(0, 0, 10) * pcad.countersink_cut("M4", 12), EXACT),
    "heat_set_pocket": (lambda d: d.heat_set_pocket(d.box("heat_set_pocket", (30, 30, 10), (0, 0, 5)), (0, 0, 10), "M3"),
                        lambda: Box(30, 30, 10, align=C_MIN) - Pos(0, 0, 10) * pcad.heat_set_insert_hole("M3"), EXACT),
    "threaded_rod": (lambda d: d.threaded_rod("threaded_rod", 6, 20, 1.0), lambda: pcad.threaded_rod(6, 20, 1.0), NEAR),
    "spur_gear": (lambda d: d.spur_gear("spur_gear", 1.5, 20, 6, bore=5), lambda: pcad.spur_gear(1.5, 20, 6, bore=5), 0.03),
    "spur_gear_hub": (lambda d: d.spur_gear("spur_gear_hub", 2, 15, 8, bore=6, hub_d=14, hub_length=6, keyway_w=2, keyway_depth=1),
                      lambda: pcad.spur_gear(2, 15, 8, bore=6, hub_d=14, hub_length=6, keyway_w=2, keyway_depth=1), 0.03),
    "helical_gear": (lambda d: d.helical_gear("helical_gear", 1.5, 20, 8, 20, bore=5),
                     lambda: pcad.helical_gear(1.5, 20, 8, 20, bore=5), NEAR),
    "ring_gear": (lambda d: d.ring_gear("ring_gear", 1.5, 40, 6), lambda: pcad.ring_gear(1.5, 40, 6), 0.03),
    "rack": (lambda d: d.rack("rack", 1.5, 6 * math.pi * 1.5, 8, 10), lambda: pcad.rack(1.5, 6 * math.pi * 1.5, 8, 10), EXACT),
    "worm": (lambda d: d.worm("worm", 1.0, 10, 20, bore=3), lambda: pcad.worm(1.0, 10, 20, bore=3), EXACT),
    "pulley_v": (lambda d: d.pulley("pulley_v", 30, 10, bore=5, groove_depth=3), lambda: pcad.pulley(30, 10, bore=5, groove_depth=3), EXACT),
    "pulley_flat": (lambda d: d.pulley("pulley_flat", 30, 10, bore=5, flange=2), lambda: pcad.pulley(30, 10, bore=5, flange=2), EXACT),
    "sprocket": (lambda d: d.sprocket("sprocket", 12, thickness=5, bore=8), lambda: pcad.sprocket(12, thickness=5, bore=8), EXACT),
    "timing_pulley": (lambda d: d.timing_pulley("timing_pulley", 20, bore=5, flange_d=16, hub_d=12, hub_l=6, setscrew_d=3),
                      lambda: pcad.timing_pulley(20, bore=5, flange_d=16, hub_d=12, hub_l=6, setscrew_d=3), EXACT),
    "cycloid_disc": (lambda d: d.cycloid_disc("cycloid_disc", 11, 30, 3, 1.5, 6, bore=12, holes=(6, 15, 6)),
                     lambda: pcad.cycloid_disc(11, 30, 3, 1.5, 6, bore=12, holes=(6, 15, 6)), EXACT),
    "hinge_a": (lambda d: d.hinge_knuckles("hinge_a", "hinge_b", "hinge_pin", 30)[0][0].split("#")[0],
                lambda: pcad.hinge_knuckles(30)[0], EXACT),
    "hinge_b": (lambda d: "hinge_b", lambda: pcad.hinge_knuckles(30)[1], EXACT),
    "hinge_pin": (lambda d: "hinge_pin", lambda: pcad.hinge_knuckles(30)[2], EXACT),
    "d_shaft": (lambda d: d.d_shaft("d_shaft", 5, 20), lambda: pcad.d_shaft(5, 20), EXACT),
    "d_bore": (lambda d: d.d_bore(d.cylinder("d_bore", 8, 10), 5, 10), lambda: Cylinder(8, 10, align=C_MIN) - pcad.d_bore_cut(5, 10), EXACT),
    "hex_hub": (lambda d: d.hex_hub("hex_hub"), lambda: pcad.hex_hub(), EXACT),
    "spline_cut": (lambda d: d.spline_cut("spline_cut", 6, 12, 5), lambda: pcad.spline_cut(6, 12, 5), EXACT),
    "tapered_link": (lambda d: d.tapered_link("tapered_link", (0, 0), 8, (30, 10), 5, 4), lambda: pcad.tapered_link((0, 0), 8, (30, 10), 5, 4), EXACT),
    "rounded_plate": (lambda d: d.rounded_plate("rounded_plate", PLATE, 4, 3, 1.0), lambda: pcad.rounded_plate(PLATE, 4, 3, 1.0), EXACT),
    "rib": (lambda d: d.rib("rib", [(0, 0), (10, 0), (0, 10)], 2), lambda: pcad.rib([(0, 0), (10, 0), (0, 10)], 2), EXACT),
    "compression_spring": (lambda d: d.compression_spring("compression_spring", 1, 10, 30), lambda: pcad.compression_spring(1, 10, 30), NEAR),
    "pattern_rectangular": (lambda d: d.pattern_rectangular(d.box("pattern_rectangular", (4, 4, 4), (2, 2, 2)), 3, 10, count2=2, spacing2=8) and "pattern_rectangular",
                            lambda: Box(4, 4, 4, align=(Align.MIN, Align.MIN, Align.MIN)), EXACT),
    "cable": (lambda d: d.cable("cable", ROUTE, 3), lambda: pcad.cable(ROUTE, 3), NEAR),
    "spoked_ring": (lambda d: d.pcad_part("spoked_ring", pcad.spoked_ring, 10, 30, 4, [0, 120, 240]),
                    lambda: pcad.spoked_ring(10, 30, 4, [0, 120, 240]), EXACT),
}


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    """every case drawn into one design; {name: body name or the exception}, the parts read back, the time"""
    path = str(tmp_path_factory.mktemp("sc") / "helpers.sc")
    names, errors = {}, {}
    t0 = time.time()
    with Design() as d:
        for case, (draw, _, _) in CASES.items():
            try:
                names[case] = draw(d)
            except Exception as e:                        # (one helper's failure must not hide the others')
                errors[case] = e
        # text: SolidCraft's font, judged by its effect, below
        d.box("text_up", (40, 20, 5), (0, 0, 2.5))
        d.text_emboss("text_up", "AB", 6, 1.0, at=(0, 0, 5))
        d.box("text_down", (40, 20, 5), (0, 0, 2.5))
        d.text_engrave("text_down", "AB", 6, 1.0, at=(0, 0, 5))
        a = d.cylinder("blend_a", 6, 30)
        b = d.cylinder(None, 4, 20, (0, -10, 15), axis="Y")
        d.blend_join(a, b, 2.0)
        notes = list(d.notes)
        d.save(path)
    secs = time.time() - t0
    parts = scraft.parts(path)
    return {"names": names, "errors": errors, "parts": parts, "secs": secs, "notes": notes, "path": path}


def _bb(shape):
    b = shape.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)


@pytest.mark.parametrize("case", list(CASES))
def test_helper_matches_pcad(built, case):
    if case in built["errors"]:
        raise built["errors"][case]
    _, ref_fn, tol = CASES[case]
    got = built["parts"][built["names"][case]]
    ref = ref_fn()
    if case == "pattern_rectangular":                       # the original and its 5 copies: six boxes' worth
        got_v = sum(built["parts"][n].volume for n in built["parts"] if n.startswith("pattern_rectangular"))
        assert got_v == pytest.approx(6 * ref.volume, rel=tol)
        return
    assert got.is_valid, case
    assert got.volume == pytest.approx(ref.volume, rel=tol), f"{case}: {got.volume:.2f} vs pcad {ref.volume:.2f}"
    size = max(1.0, max(abs(c) for c in _bb(ref)))
    for g, r in zip(_bb(got), _bb(ref)):
        assert abs(g - r) <= tol * size + 1e-6, f"{case}: box {_bb(got)} vs pcad {_bb(ref)}"


def test_text_emboss_and_engrave(built):
    plain = 40 * 20 * 5
    up, down = built["parts"]["text_up"], built["parts"]["text_down"]
    assert up.is_valid and down.is_valid
    added, taken = up.volume - plain, plain - down.volume
    ref = pcad._text("AB", 6, 1.0).volume                   # pcad's font: the same order of size
    assert 0.3 * ref < added < 3 * ref and 0.3 * ref < taken < 3 * ref
    bb = _bb(up)
    assert bb[5] == pytest.approx(6.0, abs=1e-3) and abs(bb[0] + bb[3]) < 0.5 and abs(bb[1] + bb[4]) < 0.5
    assert _bb(down)[5] == pytest.approx(5.0, abs=1e-3)


def test_blend_join_rounds_the_seam(built):
    got = built["parts"]["blend_a"]
    fused = Cylinder(6, 30, align=C_MIN) + Pos(0, -10, 15) * bd.Rot(-90, 0, 0) * Cylinder(4, 20, align=C_MIN)
    assert got.is_valid
    assert got.volume > fused.volume * 1.0005, [n for n in built["notes"] if isinstance(n, dict) and "blend_join" in n]
    assert got.volume < fused.volume * 1.05


def test_whole_library_builds_fast(built):
    assert not built["errors"], built["errors"]
    assert built["secs"] < 90, f"{len(CASES)} helpers took {built['secs']:.0f} s"
