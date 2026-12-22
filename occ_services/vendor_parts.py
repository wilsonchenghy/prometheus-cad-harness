"""
Real CAD models of bought parts from open libraries, fetched on demand and cached (never committed: some are 50 MB).

    from vendor_parts import find, vendor_step
    find("raspberry")                  # paths in the FreeCAD parts library that match
    pi = vendor_step("Electronics Parts/Boards/Raspberry/Raspberry Pi 4B/Raspberry Pi 4B.step")
    from vendor_parts import kicad
    ind = kicad("Inductor_SMD.3dshapes/L_Bourns_SRN6045TA.step")   # KiCad model: footprint frame, z = 0 on the PCB

Source: the FreeCAD parts library (github.com/FreeCAD/FreeCAD-library), every part CC-BY 3.0 (credit its author,
named in that repository's history). It holds boards (Raspberry Pi 4B / Pico, Arduino Uno / Nano / Mega, ESP32),
cameras, ultrasonic sensors, servos (SG90, ES08A, Futaba 3003), steppers, fans, heatsinks, connectors, fasteners and
more. The KiCad 3D models (gitlab.com/kicad/libraries/kicad-packages3D: connectors, chips, passives, switches, battery
holders, USB; CC-BY-SA 4.0 with the KiCad library exception for designs using them) are fetched file by file with
kicad(). Other good libraries (most need a login, or are not reachable from this sandbox): makers' own
STEP downloads (Raspberry Pi datasheets site, NVIDIA Jetson download centre, Arduino docs, ST, Pololu, SparkFun,
Adafruit's GitHub CAD repos), GrabCAD, McMaster-Carr, TraceParts, 3D ContentCentral, SnapMagic / Ultra Librarian.

Use a vendor model for looks and for checking a catalogue entry; boards.board() stays the part the checks read (its
ports and holes are data, and it is light enough for every collision check).
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path
from typing import List

FREECAD_REPO = "https://github.com/FreeCAD/FreeCAD-library"
CACHE = Path(os.environ.get("PROMETHEUS_PARTS_CACHE", str(Path.home() / ".cache" / "prometheus" / "parts")))


def _repo() -> Path:
    """a shallow, blob-less clone: the file list without the 2 GB of models; files are fetched one at a time"""
    d = CACHE / "freecad-library"
    if (d / ".git").exists() and _usable(d):
        return d
    # none yet, or a clone cut off part way (a worker killed mid-clone left .git with objects/ only: every later
    # ls-tree failed, and every library part quietly fell back to a drawn box, Dec 5). Clone beside it and swap in
    # whole, so a cut-off clone never stands where a finished one should.
    d.parent.mkdir(parents=True, exist_ok=True)
    import shutil
    import tempfile
    tmp = Path(tempfile.mkdtemp(prefix=".freecad-library.", dir=str(d.parent)))
    try:
        subprocess.run(["git", "clone", "-q", "--depth", "1", "--filter=blob:none", "--no-checkout", FREECAD_REPO,
                        str(tmp / "repo")], check=True, env={**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"}, timeout=600)
        if (d / ".git").exists() and _usable(d):       # (another process finished first)
            return d
        old = d.with_name(f".freecad-library.broken.{os.getpid()}")
        if d.exists():
            os.replace(d, old)
        os.replace(tmp / "repo", d)
        shutil.rmtree(old, ignore_errors=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return d


def _usable(d: Path) -> bool:
    """a finished clone: git can read its HEAD commit"""
    try:
        return subprocess.run(["git", "-C", str(d), "rev-parse", "--verify", "-q", "HEAD^{commit}"],
                              capture_output=True, timeout=30).returncode == 0
    except Exception:                                  # noqa: BLE001
        return False


def find(pattern: str, ext=(".step", ".stp")) -> List[str]:
    out = subprocess.run(["git", "-C", str(_repo()), "ls-tree", "-r", "--name-only", "HEAD"], check=True,
                         capture_output=True, text=True, timeout=120).stdout.splitlines()
    p = pattern.lower()
    return [f for f in out if p in f.lower() and f.lower().endswith(ext)]


def fetch(path: str) -> Path:
    """the file at ``path`` in the FreeCAD library, cached. The library moves folders now and then (Oct 2026:
    "Electronics Parts/Boards/ESP32/..." became "Computing/SingleBoardComputers/ESP32/..."), so a path that is gone is
    found again by its file name; the download goes to a temporary file first, so a failure never leaves an empty file
    in the cache that later reads as a broken STEP."""
    dst = CACHE / "files" / path
    if dst.exists() and dst.stat().st_size == 0:
        dst.unlink()
    if not dst.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        src = path
        names = subprocess.run(["git", "-C", str(_repo()), "ls-tree", "-r", "--name-only", "HEAD"], check=True,
                               capture_output=True, text=True, timeout=120).stdout.splitlines()
        if path not in names:
            base = path.rsplit("/", 1)[-1].lower()
            hits = [n for n in names if n.rsplit("/", 1)[-1].lower() == base]
            if not hits:
                raise FileNotFoundError(f"FreeCAD library: no {path} (nor any file named {base})")
            src = hits[0]
        tmp = dst.with_name(dst.name + ".part")
        with open(tmp, "wb") as fh:
            subprocess.run(["git", "-C", str(_repo()), "cat-file", "blob", f"HEAD:{src}"], check=True, stdout=fh,
                           timeout=600)
        if tmp.stat().st_size == 0:
            tmp.unlink()
            raise IOError(f"FreeCAD library: {src} came back empty")
        tmp.replace(dst)
    return dst


def _srgba(c):
    """an XCAF colour as build123d's Color takes it: (r, g, b, a), sRGB"""
    from OCP.Quantity import Quantity_TypeOfColor
    return tuple(c.GetRGB().Values(Quantity_TypeOfColor.Quantity_TOC_sRGB)) + (c.Alpha(),)


def _by_colour(tool, shp, fallback=None):
    """a shape's STEP colour: (r, g, b, a) (its faces', else its own), or a list of one per face (TopExp order) when its
    faces have several (a KiCad model fused into one solid: the PCB, the shield, the pads), or ``fallback``"""
    from OCP.Quantity import Quantity_ColorRGBA
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf

    def own(q):
        c = Quantity_ColorRGBA()
        if tool.GetColor(q, XCAFDoc_ColorSurf, c) or tool.GetColor(q, XCAFDoc_ColorGen, c):
            return _srgba(c)
        return None
    fallback = own(shp) or fallback                 # (the shape's own colour; its faces' own colours win)
    faces = []
    ex = TopExp_Explorer(shp, TopAbs_FACE)
    while ex.More():
        faces.append(own(ex.Current()) or fallback)
        ex.Next()
    return faces if len(set(faces)) > 1 else (faces[0] if faces else fallback)


def _split(shp, faces):
    """[(compound of a colour's faces, colour)] of a shape with one colour per face, for the eye"""
    import build123d as bd
    from OCP.BRep import BRep_Builder
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS_Compound
    groups: dict = {}
    ex = TopExp_Explorer(shp.wrapped, TopAbs_FACE)
    for c in faces:
        if not ex.More():
            break
        groups.setdefault(tuple(c) if c else None, []).append(ex.Current())
        ex.Next()
    out = []
    for c, fs in groups.items():
        cp, b = TopoDS_Compound(), BRep_Builder()
        b.MakeCompound(cp)
        for f in fs:
            b.Add(cp, f)
        out.append((bd.Compound(cp), c))
    return out


def _read_coloured(step: Path):
    """[(solid or loose shell, its colour: (r, g, b, a), one per face (_by_colour) or None)] of a STEP file, its
    assembly placements applied. build123d's import_step gives a part one colour (its largest face's); KiCad models
    colour each face (the body, the pins, the marking), kept here."""
    import build123d as bd
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_Label
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_SHELL, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorTool, XCAFDoc_DocumentTool, XCAFDoc_ColorGen, XCAFDoc_ColorSurf
    from OCP.Quantity import Quantity_ColorRGBA
    doc = TDocStd_Document(TCollection_ExtendedString("XCAF"))
    rd = STEPCAFControl_Reader()
    rd.SetColorMode(True)
    if rd.ReadFile(str(step)) != 1:
        raise IOError(f"cannot read {step}")
    rd.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def lab_col(lab):
        c = Quantity_ColorRGBA()
        if XCAFDoc_ColorTool.GetColor_s(lab, XCAFDoc_ColorSurf, c) or XCAFDoc_ColorTool.GetColor_s(lab, XCAFDoc_ColorGen, c):
            return _srgba(c)
        return None
    out = []

    def walk(lab, loc, inh):
        if st.IsAssembly_s(lab):
            comps = TDF_LabelSequence()
            st.GetComponents_s(lab, comps)
            for i in range(comps.Length()):
                c = comps.Value(i + 1)
                ref = TDF_Label()
                st.GetReferredShape_s(c, ref)
                walk(ref, loc.Multiplied(st.GetLocation_s(c)), lab_col(c) or lab_col(ref) or inh)
            return
        shp = st.GetShape_s(lab)
        inh = lab_col(lab) or inh
        for kind, avoid in ((TopAbs_SOLID, None), (TopAbs_SHELL, TopAbs_SOLID)):
            ex = TopExp_Explorer(shp, kind) if avoid is None else TopExp_Explorer(shp, kind, avoid)
            while ex.More():
                out.append((bd.Shape.cast(ex.Current().Moved(loc)), _by_colour(ct, ex.Current(), inh)))
                ex.Next()
    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(free.Length()):
        walk(free.Value(i + 1), TopLoc_Location(), None)
    if len({c for _, c in out if not isinstance(c, list)}) <= 1 and not any(isinstance(c, list) for _, c in out):
        # one colour for everything (the FreeCAD library's white): none,
        out = [(k, None) for k, _ in out]           # so the part's catalogue colour shows instead
    return out


_READ: dict = {}


def read_step(step: Path, split_colours: bool = False):
    """a STEP file's solids as one Compound, each child in its STEP colour (when it has one; a solid with several:
    its commonest, or with ``split_colours`` (for the eye: renders, the viewer) its faces grouped by colour, one child
    each). Read once: the solids are written beside it as <file>.brep and their colours as <file>.colors.json (in the
    same order), and read from those next time (a 50 MB board: tens of seconds as STEP, ~1 s as BREP). Returns a fresh
    copy."""
    import json
    import build123d as bd
    step = Path(step)
    if str(step) not in _READ:
        brep, cj = step.with_suffix(".brep"), step.with_suffix(".colors.json")
        if brep.exists() and cj.exists():
            from OCP.TopoDS import TopoDS_Iterator
            whole = bd.import_brep(str(brep))                         # (kept alive while iterated)
            it = TopoDS_Iterator(whole.wrapped)                       # (its direct children)
            kids = []
            while it.More():
                kids.append(bd.Shape.cast(it.Value()))
                it.Next()
            cols = json.loads(cj.read_text())
            if len(cols) != len(kids):
                cols = [None] * len(kids)
        else:
            got = _read_coloured(step)
            kids, cols = [k for k, _ in got], [c for _, c in got]
            tmp = brep.with_name(f"{brep.name}.{os.getpid()}.part")   # (its own: builds run in parallel)
            bd.export_brep(bd.Compound(kids), str(tmp))
            tmp.replace(brep)
            cj.write_text(json.dumps(cols))
        whole_, split = [], []
        for k, c in zip(kids, cols):
            if c and isinstance(c[0], (list, tuple, type(None))):    # (one colour per face)
                split += [(q, qc) for q, qc in _split(k, c)]
                c = max((f for f in c if f), key=lambda f: c.count(f), default=None)
            else:
                split.append((k, c))
            whole_.append((k, c))
        for k, c in whole_ + split:
            k.color = bd.Color(*c) if c else None
        _READ[str(step)] = ([k for k, _ in whole_], [k for k, _ in split])
    return placed(bd.Compound(children=_READ[str(step)][1 if split_colours else 0]))


def placed(shp, loc=None):
    """a read_step() compound moved by ``loc``, its children moved with it and keeping their colours (build123d moves
    a compound's shape but not its children, and its moved() deep-copies a child's whole parent tree: 2000 children,
    minutes)"""
    import build123d as bd
    loc = loc or bd.Location()
    kids = list(getattr(shp, "children", ()) or ())
    if not kids:
        return shp.moved(loc)
    out = []
    for k in kids:
        q = type(k)(k.wrapped.Moved(loc.wrapped))
        q.color, q.label = k.color, k.label
        out.append(q)
    return bd.Compound(children=out)


def vendor_step(path: str, split_colours: bool = False):
    return read_step(fetch(path), split_colours)


# makers' own models (public downloads), fetched once into the cache: key -> (url, file (in the zip), licence)
_ADA = "https://raw.githubusercontent.com/adafruit/Adafruit_CAD_Parts/main/"      # (Adafruit's CAD repo, MIT)
_SHOP = "https://cdn.shopify.com/s/files/1/0673/6848/5000/files/"                  # (AIFitLab's file store)
MAKER_MODELS = {
    "rpi5": ("https://datasheets.raspberrypi.com/rpi5/RaspberryPi5-step.zip", "rpi-5b_no_graphics.step", "MIT"),
    "pca9685": (_ADA + "815%20Servo%20Driver%2016%20Channel/815%20Servo%20Driver%2016%20Channel.step", "815.step", "MIT"),
    # Damiao QDD actuators (the makers' Creo STEP files as their retailer AIFitLab serves them; no licence stated:
    # fetched into the cache, never committed). The OpenArm, YAM and many hobby arms' joints.
    "damiao_j4310": (_SHOP + "DAMIAO_DM_J4310_2EC_V1.1_Motor.stp?v=1757500077", "DM_J4310_2EC.stp", "maker's download"),
    "damiao_j4340": (_SHOP + "DAMIAO_DM_J4340_2EC_Motor.stp?v=1757500069", "DM_J4340_2EC.stp", "maker's download"),
    "damiao_j4340p": (_SHOP + "DAMIAO_DM_J4340P_2EC_Motor.stp?v=1757500069", "DM_J4340P_2EC.stp", "maker's download"),
    # REV Robotics' 3in MAXSwerve module (NEO drive, NEO 550 steer): a mobile base's swerve corner - Mabel's three
    "rev_maxswerve_3in": ("https://revrobotics.com/content/cad/REV-21-3005.STEP", "REV-21-3005.STEP", "maker's download"),
    "damiao_j8009p": (_SHOP + "DAMIAO_DM_J8009P_2EC_Motor.stp", "DM_J8009P_2EC.stp", "maker's download"),   # (OpenArm's
    #   shoulder: 20 N m rated, 40 peak, 0.7 kg)
}
# an actuator's output face in its own file (centre, the way it looks): for actuator() to place it by
MAKER_FRAMES = {"damiao_j4310": ((0.0, -0.5, 0.0), (0.0, -1.0, 0.0)),
                "damiao_j4340": ((0.0, -0.1, 0.0), (0.0, -1.0, 0.0)),
                "damiao_j4340p": ((0.0, -0.1, 0.0), (0.0, -1.0, 0.0)),
                "damiao_j8009p": ((0.0, 0.0, 0.0), (0.0, -1.0, 0.0))}   # (D98 x 61.7, its output at y 0)
# an actuator's own tapped holes, read off those models (its frame: output face at the origin looking +z): {side:
# (screw, circle radius, count, phase deg, the holes' mouth z, depth)}. Why: a whole arm was drawn, checked and signed on
# made-up circles - M2.5 on r 12 into a flange no motor has - and could not have been bolted together (Dec 22).
# fit_audit holds every motor in a design to them
MOUNTS = {"damiao_j4310": {"output": ("M3", 13.5, 6, 0.0, 0.0, 5.0), "back": ("M3", 19.0, 4, 45.0, -46.0, 3.9)},
          "damiao_j4340": {"output": ("M3", 13.5, 6, 0.0, 0.0, 7.6), "back": ("M3", 19.0, 4, 45.0, -53.4, 3.9)},
          "damiao_j8009p": {"output": ("M5", 16.0, 6, 30.0, 0.0, 8.0), "back": ("M4", 45.0, 6, 30.0, -50.5, 4.0)}}
#   (the 8009's back holes sit 11.2 forward of its end cap, r 45 round it: its bracket needs a ring that deep)


def maker_step(key: str, split_colours: bool = False):
    """the maker's official STEP for a catalogue board (MAKER_MODELS), downloaded once and cached"""
    import io
    import urllib.request
    import zipfile
    url, member, _lic = MAKER_MODELS[key]
    dst = CACHE / "makers" / key / member
    if not dst.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
        data = urllib.request.urlopen(req, timeout=300).read()
        if url.endswith(".zip"):
            with zipfile.ZipFile(io.BytesIO(data)) as z:
                data = z.read(member)
        tmp = dst.with_name(f"{dst.name}.{os.getpid()}.part")   # (whole or not there: a parallel build read it half
        tmp.write_bytes(data)                                   #  written, "cannot read", Dec 22)
        tmp.replace(dst)
    return read_step(dst, split_colours)            # (read once: the Pi 5's STEP takes minutes, its BREP 3 s)


def actuator(key: str, face, look):
    """a maker's actuator (MAKER_MODELS, MAKER_FRAMES) with its output face's centre at ``face`` looking along
    ``look`` (a unit axis): the real model in place of a drawn cylinder, for looks and every clearance check. One
    compound, read once a process (its STEP: 1-3 s)."""
    import numpy as np
    import build123d as bd
    if key not in _ACT:                               # (its BREP kept beside the STEP: read in a fraction of the
        brep = CACHE / "makers" / key / "shape.brep"  #  STEP's 5 s, in every part process that places one)
        if brep.exists():
            _ACT[key] = bd.import_brep(str(brep))
        else:
            _ACT[key] = maker_step(key)
            bd.export_brep(_ACT[key], str(brep))
    (c, n0), n1 = MAKER_FRAMES[key], np.array(look, float) / np.linalg.norm(look)
    n0 = np.array(n0, float)
    ax = np.cross(n0, n1)
    ang = float(np.degrees(np.arctan2(np.linalg.norm(ax), np.dot(n0, n1))))
    if np.linalg.norm(ax) < 1e-9:
        ax = np.array([0.0, 0.0, 1.0]) if abs(n0[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    # (by location only: the model's geometry stays shared, so incr_cache keys it once a process - a rotate()
    #  copied it, and every part process re-measured 2800 faces each round: 2 s a motor; Dec 9)
    loc = (bd.Location(tuple(float(v) for v in face)) * bd.Location((0, 0, 0), tuple(float(v) for v in ax), ang)
           * bd.Location((-c[0], -c[1], -c[2])))
    return _ACT[key].moved(loc)


_ACT: dict = {}


KICAD_RAW = "https://gitlab.com/kicad/libraries/kicad-packages3D/-/raw/master/"


def kicad(path: str, split_colours: bool = False):
    """A KiCad library 3D model (e.g. "Package_SO.3dshapes/SOIC-14_3.9x8.7mm_P1.27mm.step"), fetched once into the
    cache. KiCad models sit in their footprint's frame: origin at the footprint origin (pin 1 or the centre), z = 0 on
    the board's top face, mm; place one with Pos(x, y, board_top) * Rot(0, 0, angle). Returns a fresh copy."""
    dst = CACHE / "kicad" / Path(path).name
    if not dst.exists() or dst.stat().st_size < 4096:
        import urllib.request
        dst.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(KICAD_RAW + path, timeout=120) as r:
            data = r.read()
        if not data.startswith(b"ISO-10303-21"):
            raise FileNotFoundError(f"no KiCad 3D model at {path}")
        dst.write_bytes(data)
    return read_step(dst, split_colours)
