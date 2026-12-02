"""Posing an assembly of modules at once (a whole suit opening for suit-up, every door of a product at once):

    ns = run_posed(path, {"FACE": 95.0 * f})          # the module run with those top-level literals replaced

A module's pose parameters are plain literals (``FACE = 0.0``: MOTION and the renderers set them by rewriting the
source). An assembly that runs its modules (``suit_mk7.py``) poses them the same way: the source re-compiled under the
module's own path, so caches keyed by filename still match. Each name must occur once as ``NAME = <number>`` at the
start of a line, or this raises (a renamed literal would silently not pose).

    OPEN_AT = {"helmet_mk7.py": {"FACE": 95.0}, "leg_mk7.py": {"THIGH_OPEN": 55.0}}
    ns = run_posed(path, scaled(OPEN_AT, os.path.basename(path), SUIT_OPEN))
"""
import re
import runpy


def run_posed(path: str, sets: dict = None) -> dict:
    """the module's namespace with its top-level literals ``sets`` replaced (plain runpy when there are none)"""
    if not sets:
        return runpy.run_path(path)
    with open(path) as fh:
        src = fh.read()
    for k, v in sets.items():
        src, n = re.subn(rf"^{re.escape(k)} = [-+0-9.eE]+", f"{k} = {float(v)!r}", src, count=1, flags=re.M)
        if n != 1:
            raise ValueError(f"posing: no literal '{k} = <number>' in {path}")
    ns = {"__name__": "<run_path>", "__file__": path}
    exec(compile(src, path, "exec"), ns)
    return ns


def scaled(table: dict, module: str, f: float) -> dict:
    """{name: value * f} for the module's entry in a table of full-open values; {} when f is 0 (closed)"""
    return {k: v * f for k, v in (table.get(module) or {}).items()} if f else {}


# ---------------------------------------------------------------------------------------------- posing by interpolation
# A video of an assembly opening (a suit's every door at once) re-ran the whole program per frame: ~10 min a frame for
# the Mk VII. When the motion is rigid per part (hinges, a lid lifted), two builds - closed and open - are enough: each
# moving part's rigid transform is recovered from its B-rep vertices (Kabsch) and any pose in between is that screw
# motion scaled (matrix log / exp), exact for a hinge. ``between(parts0, parts1)`` returns a RENDER_POSE for the
# renderer's --numeric mode (cad_bench.pbr_render).

def _verts(shape):
    import numpy as np
    return np.array([[v.X, v.Y, v.Z] for v in shape.vertices()], float)


def rigid(a, b, tol: float = 0.05):
    """the 4x4 rigid transform taking shape ``a`` onto ``b`` (same topology, moved), or None if b is not a moved a"""
    import numpy as np
    A, B = _verts(a), _verts(b)
    if len(A) != len(B) or len(A) < 3:
        return None
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = cb - R @ ca
    if np.abs((A @ R.T + t) - B).max() > tol:
        return None
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def scale_motion(M, f: float):
    """the rigid motion M taken a fraction f of the way (the screw motion: exact along a hinge)"""
    import numpy as np
    from scipy.linalg import expm, logm
    if f <= 0:
        return np.eye(4)
    if f >= 1:
        return np.asarray(M, float)
    return np.real(expm(f * logm(np.asarray(M, float))))


def between(parts0: dict, parts1: dict, param: str = "OPEN", same_tol: float = 1e-4):
    """RENDER_POSE(pose) for poses {param: f in 0..1} between two builds: {"moves": {part: 4x4}, "shapes": {}}; parts
    that are not a rigid move of their closed shape are handed back as shapes at the nearer end (warned once)"""
    import sys
    import numpy as np
    moves, swap = {}, []
    for n, a in parts0.items():
        b = parts1.get(n)
        if b is None:
            continue
        M = rigid(a, b)
        if M is None:
            swap.append(n)
        elif np.abs(M - np.eye(4)).max() > same_tol:
            moves[n] = M
    if swap:
        print(f"posing.between: {len(swap)} part(s) change shape, not only place (shown at the nearer end): "
              f"{', '.join(swap[:8])}{' ...' if len(swap) > 8 else ''}", file=sys.stderr)

    def RENDER_POSE(pose):
        f = float(pose.get(param, 0.0))
        return {"moves": {n: scale_motion(M, f).tolist() for n, M in moves.items()},
                "shapes": {n: (parts1 if f >= 0.5 else parts0)[n] for n in swap}}
    RENDER_POSE.moving = sorted(moves)
    return RENDER_POSE
