"""
Rasterise an SVG sketch to PNG with headless Chromium (for the sketch-first experiment).

    python -m cad_bench.svgshot sketch.svg sketch.png [width]
"""

import sys
from pathlib import Path


def svg_to_png(svg_path: str, png_path: str, width: int = 1000) -> None:
    from playwright.sync_api import sync_playwright
    svg = Path(svg_path).read_text()
    html = f"<html><body style='margin:0;background:#fff'><div id='s' style='width:{width}px'>{svg}</div></body></html>"
    with sync_playwright() as p:
        import os
        exe = '/opt/pw-browsers/chromium'
        b = p.chromium.launch(executable_path=exe) if os.path.exists(exe) else p.chromium.launch()
        pg = b.new_page(viewport={"width": width, "height": 800})
        pg.set_content(html)
        pg.eval_on_selector("#s svg", "e => { if (!e.getAttribute('width')) e.setAttribute('width', '100%'); }")
        pg.locator("#s").screenshot(path=png_path)
        b.close()


if __name__ == "__main__":
    svg_to_png(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 1000)
