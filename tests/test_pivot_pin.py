"""Design.pivot_pin: the bearing and pin sit in the tine without touching what they should not, on both arms: a made body
(shape(made=True)) mirrored at save keeps its holes where its pin goes (the right arm's were on the wrong side, Dec 22)"""
import os
import sys
from pathlib import Path

import pytest

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / "occ_services"), str(Path(__file__).resolve().parents[1])]
os.environ.setdefault("SOLIDCRAFT_CLI", os.path.expanduser("~/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli"))
if not Path(os.environ["SOLIDCRAFT_CLI"]).exists():
    pytest.skip("no SolidCraft", allow_module_level=True)
import scdesign  # noqa: E402
import scraft  # noqa: E402


@pytest.mark.parametrize("mirror", [False, True])
def test_pivot(tmp_path, monkeypatch, mirror):
    from build123d import Box, Pos
    if mirror:
        monkeypatch.setenv("SC_MIRROR_XZ", "1")
    f = tmp_path / "p.sc"
    d = scdesign.Design(target=str(f))
    d.shape("link", Pos(0, -10, 0) * Box(40, 20, 40), probe=False, made=True)      # its face at y 0
    d.shape("tine", Pos(0, 8, 0) * Box(40, 10, 40), probe=False, made=True)        # y 3 .. 13
    d.pivot_pin("j", (0, 0, 0), "+y", 3.0, 10.0, tine="tine", link="link")
    d.save(str(f))
    d.close()
    P = {k: v for k, v in scraft.parts(str(f)).items() if "#probe" not in k}
    pin = P["pin_j"]
    s = -1.0 if mirror else 1.0
    assert s * pin.bounding_box().center().Y > 0 or not mirror
    for k in ("link", "tine"):
        c = P[k].intersect(pin)
        v = 0.0 if c is None else sum(x.volume for x in (c if isinstance(c, list) else [c]))
        assert v < 1.0, (k, v)
    assert P["link"].volume < 32000 - 200 and P["tine"].volume < 16000 - 1500      # (the seats cut)
