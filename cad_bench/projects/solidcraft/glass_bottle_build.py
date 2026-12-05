"""Build the glass bottle (``cad_bench/projects/glass_bottle.py``) natively in SolidCraft: ``glass_bottle.sc``.

The bottle is turned (two Revolve features: the glass outside and its bore, the same (r, z) polylines as the
program's), with its thread as a Coil feature (the program's trapezoid section on the thread's helix); the cap is a
cylinder, bored, rounded on its top edge, with the inward thread and the moulding gate dimple; the LDPE liner sits in
it. The cap's pose is one SolidCraft parameter, CAP_TURN (deg unscrewed from tight, the program's MOTION): the cap and
liner turn by it and rise CAP_TURN / 360 deg x THREAD_P, on the thread's own helix.

    python cad_bench/projects/solidcraft/glass_bottle_build.py [OUT.sc] [-v]
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECTS = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "occ_services"))

from scdesign import Design                                            # noqa: E402

# the program's numbers and profiles (its own functions, run once to read them: the source of truth stays one file)
_ns: dict = {}
_src = open(os.path.join(PROJECTS, "glass_bottle.py")).read()
_src = _src[:_src.index("glass = lathe(outer_profile())")]
exec(compile(_src, "glass_bottle.py", "exec"), _ns, _ns)
g = type("G", (), _ns)


def section(h, s=1.0):
    return [(-0.2 * s, -0.9), (s * h, -0.35), (s * h, 0.35), (-0.2 * s, 0.9)]


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log, target=out_path)   # (its warm server and journal: a rebuild replays)
    d.param("CAP_TURN", "0 deg", comment="deg the cap is unscrewed from tight (the MOTION input: 0 .. 540)")
    d.param("THREAD_P", g.THREAD_P, comment="thread pitch: the cap rises one pitch a turn")
    # ---- the bottle: glass outside minus its bore, plus the thread ----------------------------------------------
    b = d.revolve("bottle", g.outer_profile(), to_axis=True)
    d.cut(b, d.revolve(None, g.inner_profile(), to_axis=True))
    d.fuse(b, d.helical_ridge(None, section(g.THREAD_H + 0.1), g.R_FINISH - 0.1, g.THREAD_Z0, g.THREAD_TURNS,
                              "THREAD_P"))
    # ---- the cap -------------------------------------------------------------------------------------------------
    c = d.cylinder("cap", g.CAP_R, g.CAP_H, (0, 0, g.CAP_Z0))
    d.cut(c, d.cylinder(None, g.CAP_BORE, g.CAP_H - g.CAP_TOP + 0.1, (0, 0, g.CAP_Z0 - 0.1)))
    d.fillet(c, [(g.CAP_R, 0.0, g.CAP_Z0 + g.CAP_H)], 1.5)                      # the top outer edge
    d.fuse(c, d.helical_ridge(None, section(g.CAP_BORE - (g.R_FINISH + 0.35), -1.0), g.CAP_BORE + 0.1,
                              g.THREAD_Z0 + g.THREAD_P / 2, g.THREAD_TURNS, "THREAD_P"))
    d.cut(c, d.sphere(None, 1.2, (0, 0, g.H_TOTAL - 0.4)))                      # moulding gate dimple
    # ---- the liner, in the cap ----------------------------------------------------------------------------------
    d.cylinder("liner", g.CAP_BORE - 0.05, g.H_TOTAL - g.CAP_TOP - g.Z_LIP, (0, 0, g.Z_LIP))
    # ---- the cap's pose: turned CAP_TURN open, risen along the thread ------------------------------------------
    d.move(["cap", "liner"], axis=(0, 0, 1), angle="CAP_TURN", origin=(0, 0, 0),
           translate=(0, 0, "CAP_TURN / 360 deg * THREAD_P"))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "glass_bottle.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"})
