"""The harness's bought-part catalogue as SolidCraft part packages (generators), so a person in the SolidCraft app
inserts the same servos, motors, bearings, inserts, rails and boards the harness's programs use: Insert > Part by its
code (`SG90`, `RPI5`, `608`), or `generator.insert {generator: "prometheus-sg90"}` over MCP.

    python -m cad_bench.sc_library build [OUT_DIR] [--only sg90,rpi5]    # default OUT_DIR: SolidCraft's generators folder
    python -m cad_bench.sc_library list

Each package is a folder `prometheus-<key>/` with `generator.toml` and the part as a `.sc` (one body per colour, in
the part's real colours: the harness's render colours, or the maker's STEP colours). Screws, nuts, washers and pins are
not packaged: SolidCraft has its own (`parts.insert`). Boards whose real model is downloaded (Raspberry Pi, KiCad)
fetch it once on the first build.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "occ_services"))

GENERATORS = Path(os.environ.get("SOLIDCRAFT_GENERATORS_DIR",
                                 Path.home() / "Library" / "Application Support" / "SolidCraft" / "generators"
                                 if sys.platform == "darwin" else Path.home() / ".local" / "share" / "solidcraft" / "generators"))

SERVO_BLUE, BLACK, STEEL, BRASS, ALU = "#2f5fb3", "#1d1e21", "#c4c8ce", "#c9a44c", "#b9bec5"


def catalogue() -> dict:
    """key -> (name, build() -> shape, colour for a part with no colours of its own)"""
    import pcad
    import boards
    cat = {
        "sg90": ("SG90 micro servo (horn: SG90-HORN)", lambda: pcad.sg90(horn=False), SERVO_BLUE),
        "sts3215": ("Feetech STS3215 serial bus servo", lambda: pcad.sts3215(), BLACK),
        "std_servo": ("Standard-size hobby servo", lambda: pcad.std_servo(), BLACK),
        "xl330": ("ROBOTIS Dynamixel XL330 serial bus servo", lambda: pcad.xl330(), BLACK),
        "microswitch": ("Lever microswitch", lambda: pcad.microswitch(), BLACK),
        "n20": ("N20 micro gearmotor", lambda: pcad.n20_gearmotor(), STEEL),
    }
    for k in pcad.FPV_MOTORS:
        cat[f"fpv_{k}"] = (f"FPV brushless motor {k}", lambda k=k: pcad.fpv_motor(k), BLACK)
    for k in pcad.BEARINGS:
        cat[f"bearing_{k}"] = (f"Ball bearing {k}", lambda k=k: pcad.ball_bearing(k), STEEL)
    for k in pcad.INSERTS:
        cat[f"insert_{k}"] = (f"Heat-set insert {k}", lambda k=k: pcad.heat_set_insert(k), BRASS)
    for k in pcad.ROD_ENDS:
        cat[f"rod_end_{k}"] = (f"Rod end {k}", lambda k=k: pcad.rod_end(size=k), STEEL)
    for k in pcad.MGN:
        cat[f"{k.lower()}_carriage"] = (f"{k} linear guide carriage", lambda k=k: pcad.mgn_carriage(k), STEEL)
    import drawn_parts
    for L in (34, 40, 48):
        cat[f"nema17_{L}"] = (f"NEMA 17 stepper, {L} mm body", lambda L=L: pcad.nema17(L), BLACK)
    for p in ("stator", "rotor"):
        cat[f"gl30_{p}"] = (f"CubeMars GL30 gimbal motor ({p})", lambda p=p: pcad.gl30(p), BLACK)
    for code, s in pcad.QDD.items():                 # the QDD actuators by the maker's code (AK70-10, RMD-X8, ...)
        cat[code.lower().replace("-", "_")] = (f"{s['maker']} {code} QDD actuator, {s['stall_Nm']:g} N m peak",
                                               lambda s=s: pcad.qdd_actuator(s), BLACK)
    cat["sg90_horn"] = ("SG90 single-arm horn", lambda: pcad.sg90_horn(), "#f2f2f0")
    cat["rpi5_active_cooler"] = ("Raspberry Pi 5 Active Cooler", lambda: drawn_parts.rpi5_active_cooler(), ALU)
    cat["rpi5_heatsink"] = ("Raspberry Pi 5 SoC heatsink", lambda: drawn_parts.rpi5_heatsink(), ALU)
    for od, w in ((65, 26), (85, 32)):
        cat[f"rc_wheel_{od}"] = (f"RC wheel {od} mm", lambda od=od, w=w: [   # (rim and tyre in their own colours)
            g for s in pcad.rc_wheel(od, w, rim_d=od * 0.8).values() for g in _groups(s, BLACK)], BLACK)
    for t in (16, 20, 36):
        cat[f"gt2_pulley_{t}t"] = (f"GT2 timing pulley {t}T, 5 mm bore",
                                   lambda t=t: pcad.timing_pulley(t, flange_d=t * 0.64 + 4, hub_d=t * 0.64, hub_l=7,
                                                                  setscrew_d=3), ALU)
    for d_in in (3, 5):
        cat[f"prop_{d_in}in"] = (f"{d_in} inch 3-blade propeller",
                                 lambda d_in=d_in: pcad.propeller(d_in, d_in, bore=1.6 if d_in < 4 else 5), "#2b2d33")
    for L in (100, 200, 300, 500):
        cat[f"extrusion_2020_{L}"] = (f"2020 aluminium extrusion, {L} mm", lambda L=L: pcad.extrusion_2020(L), ALU)
    for k in pcad.MGN:
        for L in (100, 200, 300):
            cat[f"{k.lower()}_rail_{L}"] = (f"{k} linear rail, {L} mm", lambda k=k, L=L: pcad.mgn_rail(L, k), STEEL)
    # fasteners: the common hobby / printer sizes, in common lengths (SHCS-M3X10, BHCS-M3X8, NUT-M3, WASHER-M3)
    lengths = (4, 6, 8, 10, 12, 16, 20, 25, 30, 40)
    for s in ("M2", "M2.5", "M3", "M4", "M5", "M6", "M8"):
        m, d = s.lower().replace(".", "-"), float(s[1:])
        for L in (L for L in lengths if 2 * d <= L <= 8 * d + 6):
            cat[f"shcs_{m}x{L}"] = (f"Socket head cap screw {s}x{L} (ISO 4762)",
                                    lambda s=s, L=L: pcad.socket_head_screw(s, L), BLACK)
            if s.upper() in pcad.BUTTON_HEAD and L <= 6 * d + 6:
                cat[f"bhcs_{m}x{L}"] = (f"Button head screw {s}x{L} (ISO 7380)",
                                        lambda s=s, L=L: pcad.button_head_screw(s, L, thread="cosmetic"), BLACK)
            if d >= 4 and L >= 4 * d:
                cat[f"bolt_{m}x{L}"] = (f"Hex bolt {s}x{L} (ISO 4017)", lambda s=s, L=L: pcad.hex_bolt(s, L), STEEL)
        cat[f"nut_{m}"] = (f"Hex nut {s} (ISO 4032)", lambda s=s: pcad.hex_nut(s), STEEL)
        cat[f"washer_{m}"] = (f"Washer {s} (ISO 7089)", lambda s=s: pcad.washer(s), STEEL)
    for k, c in boards.CATALOG.items():
        cat[k] = (c.get("name") or k, lambda k=k: _board(k), "#1f6b3a")
    return cat


def _board(key):
    """a board's real model with its render colours (as pbr_render shows it), else its checked envelope"""
    import boards
    from cad_bench.pbr_render import _catalogue_groups
    det = boards.detail(key)
    groups = _catalogue_groups(key, det) if det is not None else None
    if groups:
        return [(shp, "#%02x%02x%02x" % tuple(c) if not isinstance(c, str) else c) for shp, c, _fin in groups]
    return boards.board(key)


def _groups(shape, colour):
    """(solid shape, '#rrggbb') pieces: a part's solids in their own colours (pcad's drawn bought parts: a QDD
    actuator's black can and silver flange, a NEMA 17's black caps and white socket), one piece per colour, or the
    part in its family colour"""
    if isinstance(shape, list):
        return shape
    import pcad
    from build123d import Compound
    sc = pcad.solid_colors(shape)
    if not sc:
        return [(shape, colour)]
    hexc = lambda c: colour if c is None else "#%02x%02x%02x" % tuple(int(round(255 * v)) for v in c)
    by: dict = {}
    for s_, c in sc:
        by.setdefault(hexc(c), []).append(s_)
    return [(ss[0] if len(ss) == 1 else Compound(children=ss), col) for col, ss in by.items()]


def build(key: str, out: Path, cat: dict) -> Path:
    import scdesign
    name, fn, colour = cat[key]
    gid = "prometheus-" + re.sub(r"[^a-z0-9]+", "-", key.lower()).strip("-")
    pkg = out / gid
    pkg.mkdir(parents=True, exist_ok=True)
    from build123d import Compound
    by_colour: dict = {}                             # one import per colour: the Pi 5's 2826 pieces one by one took
    for shp, col in _groups(fn(), colour):           # SolidCraft over 25 min
        by_colour.setdefault(col, []).append(shp)
    d = scdesign.Design()
    try:
        for i, (col, shps) in enumerate(by_colour.items()):
            body = d.shape(f"{key}_{i}", shps[0] if len(shps) == 1 else Compound(children=shps), probe=False)
            d.s.call("call_command", id="appearance.assign", params={"bodies": [b["name"] for b in d.s.call(
                "inspect_design")["bodies"] if b["name"] == body or b["name"].startswith(body + "#")], "color": col})
        d.save(pkg / f"{gid}.sc")
    finally:
        d.s.close()
    code = key.upper().replace("_", "-")
    (pkg / "generator.toml").write_text(
        f'format = "solidcraft-generator/2"\nid = "{gid}"\nname = "{name} (Prometheus)"\nlicense = "Apache-2.0"\n'
        f'model = "{gid}.sc"\nmin_solidcraft = "0.52.0"\n\n[[template]]\npattern = "{code}"\n'
        f'description = "{name}"\n')
    return pkg


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["build", "list"])
    ap.add_argument("out", nargs="?", default=str(GENERATORS))
    ap.add_argument("--only", default="")
    a = ap.parse_args(argv)
    cat = catalogue()
    if a.cmd == "list":
        for k, (n, _f, _c) in cat.items():
            print(f"{k:28s} {n}")
        return
    keys = [k for k in a.only.split(",") if k] or list(cat)
    if not a.only:                                   # (a rebuild of everything: --only names the ones to redo)
        keys = [k for k in keys if not (Path(a.out) / ("prometheus-" + re.sub(r"[^a-z0-9]+", "-", k.lower()).strip("-")) / "generator.toml").exists()]
    bad = []
    for k in keys:
        try:
            print("built", build(k, Path(a.out), cat), flush=True)
        except Exception as e:                       # one part that will not build does not stop the rest
            bad.append(k)
            print(f"FAILED {k}: {str(e)[:200]}", flush=True)
    print(f"{len(keys) - len(bad)} of {len(keys)} packages in {a.out}" + (f"; failed: {', '.join(bad)}" if bad else ""))


if __name__ == "__main__":
    main()
