import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest


def test_save_refuses_many_made_parts_in_one_design(tmp_path, monkeypatch):
    import scdesign
    monkeypatch.delenv("SC_MONOLITHIC", raising=False)
    d = scdesign.Design.__new__(scdesign.Design)
    d._placed, d.exact = False, {"motor": object()}
    d.bodies = lambda: ["a", "b", "c", "d", "e", "motor", "motor#probe", "_t3"]
    with pytest.raises(ValueError, match="scdesign.assembly"):
        d._refuse_monolithic(tmp_path / "x.sc")
    d.bodies = lambda: ["a", "b", "c", "d", "motor", "_t3"]         # (four made parts: allowed)
    d._refuse_monolithic(tmp_path / "x.sc")
    d._placed = True                                                # (an assembly: allowed)
    d.bodies = lambda: list("abcdefgh")
    d._refuse_monolithic(tmp_path / "x.sc")
