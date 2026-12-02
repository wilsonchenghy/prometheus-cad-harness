"""
SVG -> PNG / PDF for the drawings (part_drawing) and the schematics (schem), without an LGPL dependency.

    svg_to_png(svg, "out.png", width=2339)      # or scale=4.0 (times the SVG's own size); white background
    svg_to_pdf(svg, "out.pdf")                  # vector PDF, the page the SVG's own size

Backends, in order: ``cairosvg`` when it is installed (an optional extra: LGPL-3, so it is not in requirements.txt;
existing installs keep rendering exactly as before), else headless Chromium through Playwright (already a
dependency: the viewer, the screenshots). ``PROMETHEUS_SVG=chromium`` / ``cairosvg`` forces one. Chromium runs on one
worker thread that keeps its browser between calls: the first drawing pays the launch (~1 s), the next ones ~0.1-0.3 s.
"""

from __future__ import annotations

import atexit
import os
import queue
import re
import threading
from concurrent.futures import Future
from pathlib import Path
from typing import Optional, Tuple, Union

SVG = Union[str, bytes]
_UNIT = {"px": 1.0, "": 1.0, "mm": 96 / 25.4, "cm": 96 / 2.54, "in": 96.0, "pt": 96 / 72, "pc": 16.0}


def backend() -> str:
    want = os.getenv("PROMETHEUS_SVG", "auto")
    if want in ("cairosvg", "chromium"):
        return want
    try:
        import cairosvg  # noqa: F401
        return "cairosvg"
    except Exception:                                          # noqa: BLE001 (missing, or its cairo library is)
        return "chromium"


def _text(svg: SVG) -> str:
    return svg.decode() if isinstance(svg, bytes) else svg


def svg_size(svg: SVG) -> Tuple[float, float]:
    """The SVG's own size in CSS px (96 per inch, as cairosvg): its width / height attributes, else its viewBox."""
    t = _text(svg)
    head = t[t.find("<svg"):t.find(">", t.find("<svg")) + 1]

    def attr(name):
        m = re.search(rf'\s{name}\s*=\s*["\']\s*([0-9.eE+-]+)\s*([a-z%]*)\s*["\']', head)
        if not m or m.group(2) == "%":
            return None
        return float(m.group(1)) * _UNIT.get(m.group(2), 1.0)
    w, h = attr("width"), attr("height")
    vb = re.search(r'viewBox\s*=\s*["\']\s*([0-9.eE+-]+)[ ,]+([0-9.eE+-]+)[ ,]+([0-9.eE+-]+)[ ,]+([0-9.eE+-]+)', head)
    if vb:
        vw, vh = float(vb.group(3)), float(vb.group(4))
        if w is None and h is None:
            w, h = vw, vh
        elif w is None:
            w = h * vw / vh
        elif h is None:
            h = w * vh / vw
    return float(w or 1000.0), float(h or 1000.0)


# --- Chromium, on one thread that owns the browser ---------------------------------------------------------------

_jobs: "queue.Queue" = queue.Queue()
_worker: Optional[threading.Thread] = None
_lock = threading.Lock()


def _serve():
    pw = browser = None
    while True:
        job = _jobs.get()
        if job is None:
            break
        fn, fut = job
        try:
            if browser is None or not browser.is_connected():
                from playwright.sync_api import sync_playwright       # (an ImportError goes to the caller)
                pw = pw or sync_playwright().start()
                exe = os.getenv("PROMETHEUS_CHROMIUM", "/opt/pw-browsers/chromium")
                if os.path.exists(exe):
                    browser = pw.chromium.launch(executable_path=exe, args=["--no-sandbox"])
                else:
                    try:
                        browser = pw.chromium.launch(args=["--no-sandbox"])
                    except Exception:                          # noqa: BLE001 (Playwright's own build not downloaded,
                        browser = pw.chromium.launch(channel="chrome", args=["--no-sandbox"])  # or older: Chrome)
            fut.set_result(fn(browser))
        except BaseException as e:                             # noqa: BLE001 (handed to the caller)
            fut.set_exception(e)
    try:
        if browser is not None:
            browser.close()
        if pw is not None:
            pw.stop()
    except Exception:                                          # noqa: BLE001
        pass


def _run(fn, timeout: float = 120.0):
    global _worker
    with _lock:
        if _worker is None or not _worker.is_alive():
            _worker = threading.Thread(target=_serve, name="svg-raster", daemon=True)
            _worker.start()
            atexit.register(lambda: _jobs.put(None))
    fut: Future = Future()
    _jobs.put((fn, fut))
    return fut.result(timeout=timeout)


def _page_html(svg: str, w: float, h: float, background: str) -> str:
    return (f"<!doctype html><html><head><style>html,body{{margin:0;padding:0;background:{background}}}"
            f"#s{{width:{w}px;height:{h}px;overflow:hidden}}#s>svg{{display:block;width:{w}px;height:{h}px}}"
            f"@page{{size:{w}px {h}px;margin:0}}</style></head><body><div id='s'>{svg}</div></body></html>")


def _chromium_png(svg: str, path: str, out_w: float, background: str) -> None:
    w, h = svg_size(svg)
    dpr = max(out_w / w, 0.05)

    def job(browser):
        ctx = browser.new_context(viewport={"width": max(1, int(round(w))), "height": max(1, int(round(h)))},
                                  device_scale_factor=dpr)
        try:
            pg = ctx.new_page()
            pg.set_content(_page_html(svg, w, h, background), wait_until="load")
            pg.locator("#s").screenshot(path=path)
        finally:
            ctx.close()
    _run(job)
    from PIL import Image                                       # the exact size asked for (the device scale rounds)
    want = (max(1, int(round(out_w))), max(1, int(round(out_w * h / w))))
    with Image.open(path) as im:
        if im.size != want:
            im.convert("RGB").resize(want, Image.LANCZOS).save(path)


def _chromium_pdf(svg: str, path: str, background: str) -> None:
    w, h = svg_size(svg)

    def job(browser):
        ctx = browser.new_context(viewport={"width": max(1, int(round(w))), "height": max(1, int(round(h)))})
        try:
            pg = ctx.new_page()
            pg.set_content(_page_html(svg, w, h, background), wait_until="load")
            pg.pdf(path=path, width=f"{w}px", height=f"{h}px", print_background=True, page_ranges="1",
                   margin={"top": "0", "right": "0", "bottom": "0", "left": "0"})
        finally:
            ctx.close()
    _run(job)


# --- the API ---------------------------------------------------------------------------------------------------

def svg_to_png(svg: SVG, path: Union[str, Path], width: Optional[float] = None, scale: Optional[float] = None,
               background: str = "white") -> str:
    """``width``: the PNG's width in pixels (the height follows the SVG); ``scale``: times the SVG's own size."""
    path = str(path)
    if backend() == "cairosvg":
        import cairosvg
        kw = {"output_width": int(width)} if width else {"scale": float(scale or 1.0)}
        cairosvg.svg2png(bytestring=_text(svg).encode(), write_to=path, background_color=background, **kw)
        return path
    w, _ = svg_size(svg)
    _chromium_png(_text(svg), path, float(width) if width else w * float(scale or 1.0), background)
    return path


def svg_to_pdf(svg: SVG, path: Union[str, Path], background: str = "white") -> str:
    path = str(path)
    if backend() == "cairosvg":
        import cairosvg
        cairosvg.svg2pdf(bytestring=_text(svg).encode(), write_to=path, background_color=background)
        return path
    _chromium_pdf(_text(svg), path, background)
    return path
