import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
import scraft
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)


def test_a_boss_that_touches_nothing_is_refused(tmp_path):
    """a join into a body that touches nothing of it floats inside the part (SolidCraft keeps it one body, the export
    splits it off): refused at once - a shell's mount boss 2 mm short of its wall passed silently (Dec 20)"""
    from scdesign import Design
    d = Design(target=str(tmp_path / "f.sc"))
    b = d.box_corner("b", [10, 10, 10], [0, 0, 0])
    with pytest.raises(scraft.SolidCraftError, match="touches nothing"):
        d.cylinder(None, 2, 5, (30, 0, 0), "Z", into=b)
    d.cylinder(None, 2, 5, (5, 5, 8), "Z", into=b)       # (a boss on its top: fine)
    d.close()
