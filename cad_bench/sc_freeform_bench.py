"""SolidCraft's kernel against OCCT (build123d) on the freeform operations the sculpted designs use: the same shape
built both ways, each case timed, its success and the volumes compared.

    python -m cad_bench.sc_freeform_bench [--json out.json]

Cases (each from a design in cad_bench/projects/solidcraft/):
  loft_slices     a loft through 9 closed spline slices (the mouse's body)
  hollow          that body hollowed 2 mm (OCCT: offset with the bottom open; SolidCraft: Shell, then hollow_loft)
  thicken_seat    a surface through 7 3D curves thickened 12 mm (the stool's seat)
  fillet_spout    a tube swept along a 3D S-curve fused to a spline-ring body, the join filleted 4 mm (the kettle)
  fillet_rim      the thickened seat's top rim filleted 4 mm
  rail_loft       an ellipse-section fuselage along four silhouette rails (the trainer drone)
  envelope_cuts   a 5 mm band off a spline-ring body cut by 9 copies of the body turned 5 .. 45 deg (the helmet's visor)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "occ_services"))
import scdesign                                                  # noqa: E402
import scraft                                                    # noqa: E402


# ---- the shapes, as data both kernels build from -------------------------------------------------------------------
def egg(z, n=16):
    """the mouse-like slice at height z (closed, counter-clockwise)"""
    k = math.sqrt(max(0.0, 1 - max(0.0, (z - 8.0) / 30.0) ** 2.2))
    return [(48 + (118 * (1 - math.cos(t)) / 2 - 48) * k, 30 * math.sin(t) * k * (1 - 0.06 * math.cos(t)))
            for t in [2 * math.pi * i / n for i in range(n)]]


ZS = [0.0, 8.0, 16.0, 23.0, 29.0, 33.0, 35.6, 37.2]


def seat_curves():
    z = lambda x, y: 600 + 30 * (x / 190) ** 2 - 22 * (y / 170) ** 2
    w = lambda x: 170 * math.sqrt(max(0.05, 1 - (abs(x) / 198) ** 4))
    return [[(x, -w(x) + 2 * w(x) * k / 10, z(x, -w(x) + 2 * w(x) * k / 10)) for k in range(11)]
            for x in [-190 + 380 * i / 6 for i in range(7)]]


RINGS = [(0.0, 66.0), (12.0, 76.0), (40.0, 84.0), (75.0, 78.0), (105.0, 64.0), (128.0, 52.0), (140.0, 47.0)]
SPOUT = [(70.0, 0.0, 22.0), (112.0, 0.0, 30.0), (132.0, 0.0, 75.0), (140.0, 0.0, 128.0), (165.0, 0.0, 150.0),
         (190.0, 0.0, 148.0)]
ring = lambda r, n=12: [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]
ST = [(0.0, 22.0, 22.0, 0.0), (60.0, 40.0, 45.0, 5.0), (250.0, 55.0, 60.0, 8.0), (600.0, 40.0, 45.0, 10.0),
      (880.0, 8.0, 8.0, 20.0)]


# ---- SolidCraft --------------------------------------------------------------------------------------------------------
def sc_cases():
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    out = {}

    def run(name, fn):
        t = time.time()
        try:
            with scdesign.Design() as d:
                v = fn(d)
            out[name] = {"ok": True, "s": round(time.time() - t, 2), "volume": v}
        except Exception as e:
            out[name] = {"ok": False, "s": round(time.time() - t, 2), "error": str(e)[-200:]}
    vol = lambda d, n: sum(d.measure(b)[b]["volume_mm3"] for b in d.pieces(n))   # (every piece: a cut that splits
    #   a body keeps the pieces as "n#k"; measuring "n" alone once read a right cut as removing twice the material)

    def loft_slices(d):
        d.loft("b", [(pz(z), ("spline", egg(z))) for z in ZS])
        return vol(d, "b")

    def hollow(d):
        d.loft("b", [(pz(z), ("spline", egg(z))) for z in ZS])
        try:
            d.shell("b", [(59.0, 0.0, 0.0)], 2.0)
            return vol(d, "b")
        except scraft.SolidCraftError:
            pass
        d.remove("b")
        d.hollow_loft("b", [(z, egg(z)) for z in ZS], 2.0, open_end="bottom")
        return {"via": "hollow_loft", "volume": vol(d, "b")}

    def thicken_seat(d):
        d.surface_loft("s", seat_curves(), closed=False)
        d.thicken("t", "s", 12.0)
        return vol(d, "t")

    def fillet_spout(d):
        d.loft("k", [(pz(z), ("spline", ring(r))) for z, r in RINGS])
        d.fuse("k", d.sweep(None, 6.0, SPOUT, smooth=True))
        e = [x["mid"] for x in d.edges("k") if math.dist(x["mid"], SPOUT[0]) < 40.0]
        d.fillet("k", e, 4.0)
        return vol(d, "k")

    def fillet_rim(d):
        d.surface_loft("s", seat_curves(), closed=False)
        d.thicken("t", "s", 12.0)
        d.remove("s")
        e = [x["mid"] for x in d.edges("t") if x["mid"][2] > 600 - 22 + 11.0 and x["length"] > 5.0
             and abs(x["start"][2] - x["mid"][2]) < 40]
        d.fillet("t", e, 4.0)
        return vol(d, "t")

    def rail_loft(d):
        yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
        rails = [[(x, 0.0, z + b) for x, a, b, z in ST], [(x, 0.0, z - b) for x, a, b, z in ST],
                 [(x, a, z) for x, a, b, z in ST], [(x, -a, z) for x, a, b, z in ST]]
        d.loft("f", [(yz(x, z), ("ellipse", a, b)) for x, a, b, z in ST], rails=rails)
        return vol(d, "f")

    def envelope_cuts(d):
        d.loft("o", [(pz(z), ("spline", ring(r + 5.0))) for z, r in RINGS])
        d.loft("i", [(pz(z), ("spline", ring(r))) for z, r in RINGS])
        d.cut("o", "i", keep_tools=True)
        d.intersect("o", d.box_corner(None, (200.0, 200.0, 60.0), (0.0, -100.0, 30.0)))
        done = 0
        for a in range(5, 50, 5):
            g = d.copy("i", d.tmp("g"))
            d.move([g], axis=(0, 1, 0), origin=(0.0, 0.0, 20.0), angle=float(a))
            try:
                d.cut("o", g)
                done += 1
            except scraft.SolidCraftError:
                d.remove(g)
        return {"cuts": done, "volume": vol(d, "o")}

    for name, fn in (("loft_slices", loft_slices), ("hollow", hollow), ("thicken_seat", thicken_seat),
                     ("fillet_spout", fillet_spout), ("fillet_rim", fillet_rim), ("rail_loft", rail_loft),
                     ("envelope_cuts", envelope_cuts)):
        run(name, fn)
    return out


# ---- OCCT (build123d) ------------------------------------------------------------------------------------------------
def occ_cases():
    import build123d as bd
    out = {}

    def run(name, fn):
        t = time.time()
        try:
            v = fn()
            out[name] = {"ok": True, "s": round(time.time() - t, 2), "volume": v}
        except Exception as e:
            out[name] = {"ok": False, "s": round(time.time() - t, 2), "error": f"{type(e).__name__}: {str(e)[:160]}"}

    def wire(pts, z):
        return bd.Wire([bd.Spline(*[(x, y, z) for x, y in pts], periodic=True)])

    def body():
        return bd.Solid.make_loft([wire(egg(z), z) for z in ZS])

    def loft_slices():
        return body().volume

    def hollow():
        b = body()
        bottom = min(b.faces(), key=lambda f: f.center().Z)
        return bd.offset(b, amount=-2.0, openings=[bottom]).volume

    def seat():
        u = [bd.Spline(*c) for c in seat_curves()]
        face = bd.Face.make_surface_from_curves(u[0], u[-1]) if False else None
        sec = [bd.Wire([e]) for e in u]
        srf = bd.Shell.make_loft(sec)
        return srf

    def thicken_seat():
        s = seat()
        return bd.Solid.thicken(s.faces()[0], 12.0).volume

    def kettle():
        k = bd.Solid.make_loft([bd.Wire([bd.Spline(*[(x, y, z) for x, y in ring(r)], periodic=True)]) for z, r in RINGS])
        path = bd.Wire([bd.Spline(*SPOUT)])
        prof = bd.Plane(origin=SPOUT[0], z_dir=path.tangent_at(0)) * bd.Circle(6.0)
        tube = bd.sweep(prof, path=path)
        return k.fuse(tube).clean()

    def fillet_spout():
        k = kettle()
        es = [e for e in k.edges() if (e.center() - bd.Vector(*SPOUT[0])).length < 40.0]
        return k.fillet(4.0, es).volume

    def fillet_rim():
        t = bd.Solid.thicken(seat().faces()[0], 12.0)
        es = [e for e in t.edges() if e.center().Z > 600 - 22 + 11.0 and e.length > 5.0]
        return t.fillet(4.0, es).volume

    def rail_loft():
        secs = [bd.Wire(bd.Ellipse(a, b, mode=bd.Mode.PRIVATE).edges()) if False else
                (bd.Plane(origin=(x, 0, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * bd.Ellipse(a, b)).wire()
                for x, a, b, z in ST]
        return bd.Solid.make_loft(secs).volume                     # (build123d's loft has no guide rails)

    def envelope_cuts():
        inner = bd.Solid.make_loft([bd.Wire([bd.Spline(*[(x, y, z) for x, y in ring(r)], periodic=True)]) for z, r in RINGS])
        outer = bd.Solid.make_loft([bd.Wire([bd.Spline(*[(x, y, z) for x, y in ring(r + 5.0)], periodic=True)]) for z, r in RINGS])
        band = (outer - inner) & bd.Pos(100, 0, 60) * bd.Box(200, 200, 60)
        for a in range(5, 50, 5):
            band = band - bd.Rotation(0, a, 0, ordering=bd.Extrinsic.XYZ) * inner if False else \
                band - inner.rotate(bd.Axis((0, 0, 20), (0, 1, 0)), a)
        return band.volume

    for name, fn in (("loft_slices", loft_slices), ("hollow", hollow), ("thicken_seat", thicken_seat),
                     ("fillet_spout", fillet_spout), ("fillet_rim", fillet_rim), ("rail_loft", rail_loft),
                     ("envelope_cuts", envelope_cuts)):
        run(name, fn)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--json", default=None)
    o = ap.parse_args(argv)
    sc, oc = sc_cases(), occ_cases()
    rows = []
    for k in sc:
        a, b = sc[k], oc.get(k, {})
        va = a.get("volume") if not isinstance(a.get("volume"), dict) else a["volume"].get("volume")
        vb = b.get("volume")
        agree = (abs(va - vb) / max(abs(vb), 1e-9)) if (a.get("ok") and b.get("ok") and va and vb) else None
        rows.append({"case": k, "solidcraft": a, "occt": b, "rel_volume_diff": agree})
        print(f"{k:15s} SC {'ok ' if a['ok'] else 'FAIL'} {a['s']:6.2f} s   OCCT {'ok ' if b.get('ok') else 'FAIL'} "
              f"{b.get('s', 0):6.2f} s   {'' if agree is None else f'volumes {agree:.1e} apart'}"
              f"{'' if a['ok'] else '  SC: ' + a['error'][-90:]}{'' if b.get('ok') else '  OCCT: ' + b.get('error', '')[-90:]}")
    if o.json:
        Path(o.json).write_text(json.dumps(rows, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
