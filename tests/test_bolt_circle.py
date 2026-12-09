import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
import scraft
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)


def test_bolt_circle_draws_screws_into_the_part_behind(tmp_path):
    from scdesign import Design
    d = Design(target=str(tmp_path / "b.sc"))
    d.cylinder("plate", 20.0, 6.0, (0, 0, 3.0))          # a link plate z 3..9 on a flange z 0..3
    d.cylinder("flange", 16.0, 3.0, (0, 0, 0))
    names = d.bolt_circle("plate", (0, 0, 3.0), "+z", 12.0, 6, "M2.5", grip=6.0)
    d.save(str(tmp_path / "b.sc"))
    d.close()
    p = scraft.parts(str(tmp_path / "b.sc"))
    assert len(names) == 6 and all(n in p for n in names)
    bb = p[names[0]].bounding_box()
    assert abs(bb.max.Z - (9.0 + 2.5)) < 0.05 and bb.min.Z < 3.0 - 3.0   # (head on the plate's face, 4 into the flange)
    assert p["plate"].intersect(p[names[0]]) is None or p["plate"].intersect(p[names[0]]).volume < 1.0   # (its hole)
