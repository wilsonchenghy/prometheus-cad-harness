"""occ_services.svg_raster: SVG -> PNG / PDF without the LGPL cairosvg (headless Chromium), cairosvg when installed."""
import pytest
from PIL import Image

from occ_services import svg_raster as R

SVG = ('<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="148.5mm" viewBox="0 0 210 148.5">'
       '<rect x="10" y="10" width="190" height="128.5" fill="none" stroke="#000" stroke-width="0.7"/>'
       '<text x="20" y="40" font-size="10">PROMETHEUS</text><circle cx="150" cy="80" r="20" fill="#000"/></svg>')


def _backends():
    out = []
    try:
        import cairosvg  # noqa: F401
        out.append("cairosvg")
    except Exception:
        pass
    try:
        import playwright  # noqa: F401
        out.append("chromium")
    except Exception:
        pass
    return out or [pytest.param("none", marks=pytest.mark.skip("no rasteriser installed"))]


def test_svg_size_units():
    assert R.svg_size(SVG) == pytest.approx((210 * 96 / 25.4, 148.5 * 96 / 25.4))
    assert R.svg_size('<svg viewBox="0 0 400 200">') == (400.0, 200.0)
    assert R.svg_size('<svg width="300" viewBox="0 0 400 200">') == (300.0, 150.0)


@pytest.mark.parametrize("backend", _backends())
def test_png_and_pdf(backend, tmp_path, monkeypatch):
    monkeypatch.setenv("PROMETHEUS_SVG", backend)
    png = R.svg_to_png(SVG, tmp_path / "a.png", width=1200)
    im = Image.open(png).convert("L")
    assert im.size == (1200, round(1200 * 148.5 / 210))                # the size asked for
    assert im.getpixel((5, 5)) > 245                                    # white background
    assert im.getpixel((int(1200 * 150 / 210), int(1200 * 80 / 210))) < 60    # the filled circle
    png2 = R.svg_to_png(SVG, tmp_path / "b.png", scale=0.5)
    assert Image.open(png2).size[0] == round(210 * 96 / 25.4 * 0.5)
    pdf = R.svg_to_pdf(SVG, tmp_path / "a.pdf")
    data = open(pdf, "rb").read()
    assert data.startswith(b"%PDF")
    from pypdf import PdfReader
    page = PdfReader(pdf).pages
    assert len(page) == 1
    w = float(page[0].mediabox.width)
    assert abs(w - 210 / 25.4 * 72) < 3                                 # A5 landscape width in points


def test_auto_prefers_cairosvg_when_installed(monkeypatch):
    monkeypatch.delenv("PROMETHEUS_SVG", raising=False)
    try:
        import cairosvg  # noqa: F401
        assert R.backend() == "cairosvg"
    except Exception:
        assert R.backend() == "chromium"
    monkeypatch.setenv("PROMETHEUS_SVG", "chromium")
    assert R.backend() == "chromium"
