"""
Structural check of a part under declared load cases: does it hold, and how far does it bend?

    STRUCTURE = [{"part": "forearm_frame", "material": "6061-T6",          # or {"E": MPa, "yield": MPa}
                  "fixed": [{"at": [x, y, z], "r": 4}, ...],                 # clamped where it bolts on (mm, world),
                                                                            # or {"box": [[x0,y0,z0], [x1,y1,z1]]}
                  "loads": [{"at": [x, y, z], "r": 5, "force": [0, 0, -67],   # N, spread over the part's nodes
                             "moment": [0, 20.0, 0]}],                     # N m about "at" (optional): a load
                                                                            # applied further out, carried in
                  "safety": 2.0, "max_deflection_mm": 0.5}]                 # within r of "at"

- Method: linear-elastic FEA on voxels. The part is voxelized on its own grid (the pitch set by a cell budget, 60k
  cells, or the case's "pitch" / "max_cells"): a cell is meshed when its centre is inside (rays along the three axes),
  its stiffness scaled by how much of it is solid, so a wall keeps its thickness between whole cells; each voxel is a
  trilinear hex (scikit-fem). A part whose walls come out under 3 cells is solved again finer, within REFINE_CELLS.
  (Until Oct 12 the cells were read off trimesh's own voxel grid, offset from this one: a 4 mm wall became 5.3 mm at a
  1.33 mm pitch, 60 % too stiff, and a GRP chair shell passed at 42 mm that sags 170.) Nodes within r of a "fixed" point are
  clamped (a bolt face / pilot bore); each load is spread evenly over the nodes within r of its point.
- Output: peak von Mises stress at the nodes (Gauss-point stresses extrapolated to the corners and averaged; the
  clamp and load patches are left out: they are idealised), margin = yield / peak, the 99th percentile (if the peak
  is far above it, it is one voxel corner), and the mean displacement of the load patch.
- Accuracy: validated on a cantilever against beam theory (10 x 10 x 100 mm, 100 N: root stress 60.6 vs 60.0 MPa, tip
  deflection 0.552 vs 0.581 mm at 1 mm voxels).
  Voxel steps make stress at sharp corners unreliable: read it as a sizing check, not a certification.
"""

from __future__ import annotations

import os
import time
from typing import Dict, List, Optional

import numpy as np

MATERIALS = {                                  # E (MPa), yield (MPa), nu
    "6061-T6": (68900.0, 276.0, 0.33),
    "7075-T6": (71700.0, 503.0, 0.33),
    "steel": (200000.0, 350.0, 0.29),
    "PLA": (3500.0, 50.0, 0.36),
    "PETG": (2100.0, 50.0, 0.38),
    "ABS": (2200.0, 40.0, 0.35),
    "PA12-CF": (6000.0, 70.0, 0.35),
    "nylon": (2500.0, 50.0, 0.39),
    # typical datasheet values, the ones the night's designs typed in by hand (check your supplier's sheet)
    "Zamak 3": (96000.0, 208.0, 0.27),            # die-cast zinc
    "stainless 304": (193000.0, 215.0, 0.29),
    "birch plywood": (9000.0, 35.0, 0.30),        # along the face grain, bending
    "carbon fibre plate": (50000.0, 450.0, 0.30),  # quasi-isotropic woven sheet
    "POM": (2800.0, 65.0, 0.35),
    "polycarbonate": (2400.0, 60.0, 0.37),
    "acrylic": (3200.0, 65.0, 0.37),
}


def _material(m):
    if isinstance(m, dict):
        return float(m["E"]), float(m["yield"]), float(m.get("nu", 0.33))
    if m not in MATERIALS:
        raise ValueError(f"unknown material {m!r}: use one of {sorted(MATERIALS)} or {{'E': MPa, 'yield': MPa}}")
    return MATERIALS[m]


def _trimesh(shape):
    import trimesh
    if isinstance(shape, trimesh.Trimesh):           # (a part read off an exported mesh: strength_check)
        return shape
    try:
        from kinematics import _manifold
    except ImportError:
        from .kinematics import _manifold
    mf = _manifold(shape, tol=0.02)
    if mf is not None:
        m = mf.to_mesh()
        return trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)
    v, t = shape.tessellate(0.02, 0.2)
    return trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=True)


WALL_CELLS = 3.0             # cells through a wall for linear hexes to bend about right
REFINE_CELLS = 150_000       # a thin-walled part is re-meshed finer automatically up to this many cells (~6 GB)


def _wall_cells(occ):
    """{p10, median}: how many voxels lie through the part's walls, from the distance transform's ridge (the middle
    cell of a wall k cells thick lies about k / 2 from the outside)"""
    try:
        from scipy.ndimage import distance_transform_edt, maximum_filter
    except ImportError:
        return None
    dt = distance_transform_edt(np.pad(occ, 1))[1:-1, 1:-1, 1:-1]
    ridge = occ & (dt >= maximum_filter(dt, size=3) - 1e-9)
    k = 2.0 * dt[ridge] - 0.5           # (cell-centred: walls of 1 or 2 cells read 1.5, of 3 or 4 read 3.5)
    if not len(k):
        return None
    return {"p10": round(float(np.percentile(k, 10)), 1), "median": round(float(np.median(k)), 1)}


def _axis_fill(tm, lo, pitch, n):
    """(solid, fill): solid[i, j, k] = the cell's centre is inside the mesh (by ray parity along z, x and y, at
    least two agreeing); fill = the smallest of the three fractions of the cell's centre lines that lie inside (a wall
    square to an axis fills the cells it cuts by its thickness's remainder along that axis). None without a ray
    caster or on a ray that hits an odd number of times too often (an open mesh)"""
    try:
        tm.ray.intersects_location
    except Exception:
        return None
    n = list(n)
    frac = np.zeros([3] + n)
    inside = np.zeros([3] + n, dtype=bool)
    odd = 0
    for ax in range(3):
        a, b = [k for k in range(3) if k != ax]
        ga, gb = np.meshgrid(np.arange(n[a]), np.arange(n[b]), indexing="ij")
        org = np.zeros((ga.size, 3))
        org[:, a] = lo[a] + pitch * (ga.ravel() + 0.5)
        org[:, b] = lo[b] + pitch * (gb.ravel() + 0.5)
        org[:, ax] = lo[ax] - pitch
        d = np.zeros(3)
        d[ax] = 1.0
        try:
            loc, ri, _ = tm.ray.intersects_location(org, np.tile(d, (len(org), 1)), multiple_hits=True)
        except Exception:
            return None
        t_all = loc[:, ax] - lo[ax]                             # along the axis, from the grid's start
        order = np.lexsort((t_all, ri))
        ri, t_all = ri[order], t_all[order]
        starts = np.searchsorted(ri, np.arange(len(org)))
        ends = np.searchsorted(ri, np.arange(len(org)), side="right")
        edges = (np.arange(n[ax] + 1) * pitch)
        cen = (np.arange(n[ax]) + 0.5) * pitch
        for r in np.nonzero(ends > starts)[0]:
            t = t_all[starts[r]:ends[r]]
            t = t[np.concatenate([[True], np.diff(t) > 1e-7])]  # a hit on an edge shared by two triangles: once
            if len(t) % 2:
                odd += 1
                continue
            i, j = ga.ravel()[r], gb.ravel()[r]
            line = np.zeros(n[ax])
            ins = np.zeros(n[ax], dtype=bool)
            for t0, t1 in zip(t[0::2], t[1::2]):
                line += np.clip(np.minimum(edges[1:], t1) - np.maximum(edges[:-1], t0), 0.0, None)
                ins |= (cen > t0) & (cen < t1)
            idx = [slice(None)] * 3
            idx[a], idx[b] = i, j
            frac[(ax,) + tuple(idx)] = line / pitch
            inside[(ax,) + tuple(idx)] = ins
    if odd > 0.02 * sum(n[a] * n[b] for a, b in ((1, 2), (0, 2), (0, 1))):
        return None
    solid = inside.sum(axis=0) >= 2
    return solid, np.clip(frac.min(axis=0), 0.05, 1.0)


def solve_case(shape, case: Dict, pitch: Optional[float] = None, max_cells: int = 60_000) -> Dict:
    """one load case; a part whose walls come out under WALL_CELLS cells thick is solved again finer, within
    REFINE_CELLS (unless the case fixes its own "pitch")"""
    rep = _solve_case(shape, case, pitch, max_cells)
    w = rep.get("wall_cells")
    if pitch is None and "pitch" not in case and w and w["median"] < WALL_CELLS:
        p2 = rep["pitch_mm"] * w["median"] / WALL_CELLS
        est = rep["cells"] * (rep["pitch_mm"] / p2) ** 3
        if est <= REFINE_CELLS:
            fine = _solve_case(shape, case, p2, int(est) + 1)
            fine["refined_from"] = {"pitch_mm": rep["pitch_mm"], "wall_cells": w, "deflection_mm": rep["deflection_mm"]}
            return fine
    return rep


def _direct_solve(A, b):
    """A sparse direct solve with MKL PARDISO (pypardiso; x86 only, optional). None when it is not installed, is
    turned off (STRUCTURE_SOLVER=amg), fails in any way (memory under the runner's cap, no MKL), or its answer is not
    finite or does not solve the system: the caller then uses the same mesh's multigrid, so a failure can never
    quietly coarsen the mesh or change the answer beyond the multigrid's own tolerance."""
    if os.getenv("STRUCTURE_SOLVER", "auto") == "amg":
        return None
    try:
        import pypardiso
        x = pypardiso.spsolve(A, b)
        if not np.all(np.isfinite(x)):
            return None
        nb = float(np.linalg.norm(b))
        if nb > 0 and float(np.linalg.norm(A @ x - b)) > 1e-8 * nb:      # the multigrid's own tolerance
            return None
        return x
    except Exception:                                           # noqa: BLE001 (any failure: the multigrid)
        return None


def _solve_case(shape, case: Dict, pitch: Optional[float] = None, max_cells: int = 60_000) -> Dict:
    # 60k cells fits a 4 GB sandbox (120k ran out of memory); a finer mesh: "pitch": mm in the case
    import skfem
    from skfem.models.elasticity import lame_parameters, linear_elasticity
    from scipy.sparse.linalg import cg, spsolve
    t0 = time.time()
    E, sy, nu = _material(case.get("material", "6061-T6"))
    tm = _trimesh(shape)
    lo, hi = tm.bounds
    ext = hi - lo
    if pitch is None:
        # (the cell budget sets the pitch; the box's extent only bounds the grid of cell centres that is tested. The
        #  mesh used to be the whole box's tensor grid with the empty cells removed, which capped the pitch at 1/60 of
        #  the smallest extent: a 10 mm chair shell in a 0.5 x 0.9 m box got one cell through its wall)
        max_cells = int(case.get("max_cells", max_cells))
        pitch = max(float(case.get("pitch", 0.0)), (tm.volume / max_cells) ** (1 / 3), min(ext) / 400.0,
                    (float(np.prod(ext)) / 2e7) ** (1 / 3))          # (at most 2e7 cell centres tested: ~1.5 GB)
    n = [max(1, int(np.ceil(e / pitch))) for e in ext]
    # which cells are solid, and how full: rays along the three axes through every line of cell centres (the part's
    # own grid; trimesh's voxels sit on a grid of their own, which turned a 4 mm wall into 5.3 at a 1.33 mm pitch and
    # put the strip's deflection 60 % low). A cell is meshed if its centre is inside; its stiffness is scaled by how
    # much of it the part fills, so a wall keeps its thickness between whole cells
    fill = _axis_fill(tm, lo, pitch, n)
    if fill is not None:
        occ, weight_grid = fill
    else:                                                       # (no ray caster: trimesh's voxels, whole cells)
        vg = tm.voxelized(pitch).fill()
        ii, jj, kk = np.meshgrid(*[np.arange(k) for k in n], indexing="ij")
        cen = np.stack([lo[0] + pitch * (ii + 0.5), lo[1] + pitch * (jj + 0.5), lo[2] + pitch * (kk + 0.5)], -1).reshape(-1, 3)
        occ, weight_grid = vg.is_filled(cen).reshape(n), None
    if occ.sum() < 8:
        raise ValueError("the part voxelized to almost nothing: pass a smaller pitch")
    cells = np.argwhere(occ)
    weight = weight_grid[occ] if weight_grid is not None else np.ones(len(cells))
    # only the occupied cells are meshed, their corners numbered once, in the corner order of skfem's own tensor mesh
    # (so every element keeps the same local dof order as one cube)
    walls = _wall_cells(occ)
    if walls is not None:                                       # (a shell's mean wall, 2 V / A: the ridge of the
        mean = 2.0 * tm.volume / max(tm.area, 1e-9) / pitch     #  distance transform reads oblique walls thin)
        walls = {"p10": walls["p10"], "median": round(max(walls["median"], mean), 1)}
    one = skfem.MeshHex.init_tensor(*[np.array([0.0, 1.0])] * 3)
    offs = np.round(one.p[:, one.t[:, 0]].T).astype(int)                 # (8, 3) corner offsets, local order
    corners = cells[:, None, :] + offs[None]
    flat = (corners[..., 0] * (n[1] + 1) + corners[..., 1]) * (n[2] + 1) + corners[..., 2]
    uniq, inv = np.unique(flat, return_inverse=True)
    pts = np.stack(np.unravel_index(uniq, (n[0] + 1, n[1] + 1, n[2] + 1)), 0).astype(float) * pitch + lo[:, None]
    mesh = skfem.MeshHex(pts, inv.reshape(-1, 8).T.copy())
    e = skfem.ElementVector(skfem.ElementHex1())
    basis = skfem.Basis(mesh, e, intorder=2)
    lam, mu = lame_parameters(E, nu)
    # every voxel is the same cube: its 24 x 24 stiffness is computed once and scattered (skfem's generic assembly
    # took minutes at 1e5 cells)
    cube = skfem.MeshHex.init_tensor(*[np.array([0.0, pitch])] * 3)
    b1 = skfem.Basis(cube, e, intorder=2)
    ed1 = b1.element_dofs[:, 0]
    Ke = skfem.asm(linear_elasticity(lam, mu), b1).toarray()[np.ix_(ed1, ed1)]
    ed = basis.element_dofs                                     # (24, nelem), same local order (tensor mesh)
    from scipy.sparse import coo_matrix
    rows = np.repeat(ed, 24, axis=0).ravel()
    cols = np.tile(ed, (24, 1)).ravel()
    vals = (Ke.reshape(-1)[:, None] * weight[None, :]).ravel()
    K = coo_matrix((vals, (rows, cols)), shape=(basis.N, basis.N)).tocsr()
    P = mesh.p.T
    f = np.zeros(K.shape[0])
    load_nodes = []
    for ld in case.get("loads") or []:
        at, r = np.asarray(ld["at"], float), float(ld.get("r", 3.0))
        idx = np.nonzero(np.linalg.norm(P - at, axis=1) <= max(r, pitch * 1.01))[0]
        if not len(idx):
            raise ValueError(f"no material within r={r} of load point {tuple(at)}")
        F = np.asarray(ld.get("force", (0, 0, 0)), float)
        M = np.asarray(ld.get("moment", (0, 0, 0)), float) * 1000.0     # N m -> N mm
        r = P[idx] - at
        # least-norm nodal forces with sum f = F and sum r x f = M (a force plus a couple spread over the patch)
        n_ = len(idx)
        A = np.zeros((6, 3 * n_))
        for k in range(3):
            A[k, k::3] = 1.0
        A[3, 1::3], A[3, 2::3] = -r[:, 2], r[:, 1]               # (r x f)_x = ry fz - rz fy
        A[4, 0::3], A[4, 2::3] = r[:, 2], -r[:, 0]               # (r x f)_y = rz fx - rx fz
        A[5, 0::3], A[5, 1::3] = -r[:, 1], r[:, 0]               # (r x f)_z = rx fy - ry fx
        fn = np.linalg.lstsq(A, np.concatenate([F, M]), rcond=None)[0].reshape(n_, 3)
        for k in range(3):
            np.add.at(f, basis.nodal_dofs[k, idx], fn[:, k])
        load_nodes.append(idx)
    fixed, fixed_nodes = [], []
    for fx in case.get("fixed") or []:
        if "box" in fx:                                         # every node inside an axis-aligned box (a clamped face)
            b0, b1 = (np.asarray(v, float) for v in fx["box"])
            idx = np.nonzero(np.all((P >= b0 - 1e-6) & (P <= b1 + 1e-6), axis=1))[0]
        else:
            at, r = np.asarray(fx["at"], float), float(fx.get("r", 3.0))
            idx = np.nonzero(np.linalg.norm(P - at, axis=1) <= max(r, pitch * 1.01))[0]
        if not len(idx):
            raise ValueError(f"no material at fixed support {fx}")
        fixed.append(basis.nodal_dofs[:, idx].ravel())
        fixed_nodes.append(idx)
    if not fixed:
        raise ValueError("no fixed points: the part would fly away")
    D = np.unique(np.concatenate(fixed))
    I = np.setdiff1d(np.arange(K.shape[0]), D)
    Kii = K[I][:, I].tocsr()
    u = np.zeros(K.shape[0])
    solver = "superlu"
    direct = _direct_solve(Kii, f[I])                           # MKL PARDISO when installed (x86): 4-5x the multigrid
    if direct is not None:
        u[I], solver = direct, "pardiso"
    else:
        try:                                                    # algebraic multigrid: seconds for 1e5 cells
            import pyamg
            xyz = np.zeros((basis.N, 3))                            # rigid-body modes: AMG for elasticity needs them
            for k in range(3):
                xyz[basis.nodal_dofs[k]] = mesh.p.T
            comp = np.zeros(basis.N, int)
            for k in range(3):
                comp[basis.nodal_dofs[k]] = k
            B = np.zeros((basis.N, 6))
            for k in range(3):
                B[comp == k, k] = 1.0
            X, Y, Z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
            B[comp == 0, 3], B[comp == 1, 3] = -Y[comp == 0], X[comp == 1]      # about z
            B[comp == 1, 4], B[comp == 2, 4] = -Z[comp == 1], Y[comp == 2]      # about x
            B[comp == 2, 5], B[comp == 0, 5] = -X[comp == 2], Z[comp == 0]      # about y
            ml = pyamg.smoothed_aggregation_solver(Kii, B=B[I], max_coarse=500)
            u[I] = ml.solve(f[I], tol=1e-8, accel="cg", maxiter=400)
            solver = "amg"
        except ImportError:
            u[I] = spsolve(Kii.tocsc(), f[I])
    # stress: at the quadrature points, extrapolated to each element's corners (inverse of the shape functions at
    # the Gauss points), then averaged at the nodes: the surface value a beam's outer fibre sees
    G = basis.interpolate(u).grad                              # (3, 3, nelem, nqp): du_i/dx_j
    eps = 0.5 * (G + G.transpose(1, 0, 2, 3))
    tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
    sig = 2 * mu * eps
    for a in range(3):
        sig[a, a] = sig[a, a] + lam * tr
    Xq = basis.X                                                # (3, nqp) reference Gauss points
    el = skfem.ElementHex1()
    Nq = np.array([el.lbasis(Xq, i)[0] for i in range(8)]).T  # (nqp, 8)
    E2C = np.linalg.pinv(Nq)                                    # corners from Gauss-point values
    nn, ne = mesh.p.shape[1], mesh.t.shape[1]
    acc = np.zeros((6, nn))
    cnt = np.bincount(mesh.t.ravel(), minlength=nn).astype(float)
    comps = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2)]
    for c, (a, b) in enumerate(comps):
        corner = (E2C @ sig[a, b].T)                            # (8, nelem)
        np.add.at(acc[c], mesh.t.ravel(), corner.ravel())
    sn = acc / np.maximum(cnt, 1)
    vm_n = np.sqrt(0.5 * ((sn[0] - sn[1]) ** 2 + (sn[1] - sn[2]) ** 2 + (sn[2] - sn[0]) ** 2)
                   + 3 * (sn[3] ** 2 + sn[4] ** 2 + sn[5] ** 2))
    # clamp and load patches are idealised (perfectly rigid / point-like): their nodes over-read, leave them out
    skip = np.zeros(nn, bool)
    for ix in load_nodes:
        skip[ix] = True
    for ix in fixed_nodes:
        skip[ix] = True
    vm = vm_n[~skip] if (~skip).any() else vm_n
    ec = mesh.p[:, ~skip] if (~skip).any() else mesh.p
    disp = np.linalg.norm(u[basis.nodal_dofs].T, axis=1)
    at_load = max((float(disp[ix].mean()) for ix in load_nodes), default=0.0)
    peak, p99 = float(vm.max()), float(np.percentile(vm, 99))
    sf = float(case.get("safety", 2.0))
    rep = {"part": case.get("part"), "material": case.get("material", "6061-T6"), "pitch_mm": round(pitch, 3),
           "cells": int(mesh.t.shape[1]), "vm_peak_MPa": round(peak, 1), "vm_p99_MPa": round(p99, 1),
           "at": [round(float(c), 1) for c in ec[:, int(vm.argmax())]], "yield_MPa": sy,
           "margin": round(sy / peak, 2) if peak > 0 else None, "safety": sf,
           "deflection_mm": round(at_load, 4), "max_disp_mm": round(float(disp.max()), 4),
           "solve_s": round(time.time() - t0, 1), "solver": solver}
    if walls is not None:
        rep["wall_cells"] = walls
    # printed parts: stress normal to the layers (the weak direction: ~half the in-plane strength in FDM)
    bd = case.get("build_dir")
    if bd is not None:
        n_ = np.asarray(bd, float)
        n_ = n_ / np.linalg.norm(n_)
        S = np.array([[sn[0], sn[3], sn[5]], [sn[3], sn[1], sn[4]], [sn[5], sn[4], sn[2]]])   # (3, 3, nodes)
        snn = np.einsum("i,ijk,j->k", n_, S, n_)
        snn = snn[~skip] if (~skip).any() else snn
        rep["across_layers_MPa"] = round(float(max(snn.max(), 0.0)), 1)                     # tension opens layers
        rep["layer_strength_MPa"] = round(sy * float(case.get("layer_factor", 0.5)), 1)
    probs = []
    if "across_layers_MPa" in rep and rep["across_layers_MPa"] * sf > rep["layer_strength_MPa"]:
        probs.append(f"tension across the print layers {rep['across_layers_MPa']:g} MPa x safety {sf:g} exceeds the "
                     f"{rep['layer_strength_MPa']:g} MPa layer strength: turn the part on the bed so the main tension "
                     f"runs along the layers, or thicken it")
    # a peak right at a small support, far above the rest of the part, is the support's corner, not the part (a pivot
    # fixed by a 3 mm sphere read 292 MPa where the part sees ~10): say so before "thicken it"
    fx = mesh.p[:, np.concatenate(fixed_nodes)].T if fixed_nodes else np.zeros((0, 3))
    at_fix = bool(len(fx)) and float(np.min(np.linalg.norm(fx - ec[:, int(vm.argmax())][None, :], axis=1))) < 3 * pitch
    if at_fix and peak > 3 * p99:
        rep["support_artefact"] = True
    lx = mesh.p[:, np.concatenate(load_nodes)].T if load_nodes else np.zeros((0, 3))   # the same beside a small load
    if not at_fix and len(lx) and peak > 3 * p99 and \
            float(np.min(np.linalg.norm(lx - ec[:, int(vm.argmax())][None, :], axis=1))) < 3 * pitch:
        rep["load_artefact"] = True                # (a 6 mm load on a cored grip read 126 MPa where the part sees 27)
    if peak * sf > sy:
        if rep.get("load_artefact"):
            probs.append(f"stress {peak:.0f} MPa right under a small load near {tuple(rep['at'])}, while 99 % of the part "
                         f"is under {p99:.0f} MPa: probably the load's footprint, not the part. Spread the load over its "
                         f"real contact (\"r\" the size of the palm, pad or pin that pushes there); if it stays above the "
                         f"{sy:g} MPa yield x safety {sf:g}, thicken the section there")
        elif rep.get("support_artefact"):
            probs.append(f"stress {peak:.0f} MPa right beside a fixed support near {tuple(rep['at'])}, while 99 % of the "
                         f"part is under {p99:.0f} MPa: probably the support, not the part. Fix the whole face or bore "
                         f"the part is really held by (a pin's hole: \"r\" >= the hole's radius) and spread a pin's load over "
                         f"its contact; if it stays above the {sy:g} MPa yield x safety {sf:g}, thicken the section there")
        else:
            probs.append(f"stress {peak:.0f} MPa near {tuple(rep['at'])} x safety {sf:g} exceeds "
                         f"the {sy:g} MPa yield: thicken the section there, add a rib or gusset, or shorten the lever")
    lim = case.get("max_deflection_mm")
    if walls is not None and walls["median"] < WALL_CELLS:
        rep["note"] = (f"{walls['median']:g} cells through the walls (median): bending is a little stiff there "
                       f"(a 4 mm strip: 16 % at 2 cells, 7 % at 4); a finer \"pitch\" settles it")
    if lim is not None and at_load > float(lim):
        probs.append(f"deflects {at_load:.3g} mm at the load, over the {float(lim):g} mm allowed: add depth (stiffness "
                     f"grows with the cube of section height)")
    if probs:
        rep["problems"] = probs
    return rep


def structure_report(parts, cases: List[Dict], budget_s: float = 240.0) -> List[Dict]:
    shapes = dict(parts)
    out, t0 = [], time.process_time()        # (CPU seconds: other work on the machine does not cut it short)
    for c in cases or []:
        name = c.get("part")
        if time.process_time() - t0 > budget_s:
            out.append({"part": name, "error": "time budget exhausted"})
            continue
        names = str(name).split("+")                     # "frame+lid": bolted parts analysed as one body
        if any(n not in shapes for n in names):
            out.append({"part": name, "error": f"unknown part {name!r}"})
            continue
        try:
            shp = shapes[names[0]]
            for n in names[1:]:
                shp = shp.fuse(shapes[n])
            cells, r = int(c.get("max_cells", 60_000)), None
            for _try in range(3):                         # out of memory (the sandbox also holds the assembly): coarser
                try:
                    r = solve_case(shp, c, max_cells=cells)
                    break
                except MemoryError:
                    import gc
                    gc.collect()
                    cells //= 2
            if r is None:
                raise MemoryError(f"out of memory even at {cells * 2} cells: pass a coarser 'pitch'")
            if cells < 60_000:
                r["note"] = (f"meshed at <= {cells} cells because the first try ran out of memory: a coarse mesh reads "
                             f"stress peaks LOW, so treat the margin as optimistic")
            f = [sum(float(l.get("force", [0, 0, 0])[k]) for l in c.get("loads") or []) for k in range(3)]
            out.append({"part": name, "F_N": [round(v, 1) for v in f], **{k: v for k, v in r.items() if k != "part"}})
        except Exception as e:
            out.append({"part": name, "error": f"{type(e).__name__}: {e}"})
    return out


# ---------------------------------------------------------------------------------------------------------------------
# Bolted joints: BOLTS = [{"name": "ak60_flange", "at": [[x, y, z], ...] (bolt centres), "axis": [ax, ay, az],
#   "size": "M3", "grade": "8.8" | "12.9" | "A2-70", "tapped_in": "6061-T6" | "PLA" | ... | "insert" | "nut",
#   "engagement_mm": 4.5, "force": [Fx, Fy, Fz] N, "moment": [Mx, My, Mz] N m (about the pattern's centroid),
#   "safety": 2}]
# Rigid-plate model: the axial force is shared equally, the in-plane moment gives each bolt a tension linear in its
# distance from the neutral axis through the centroid (sum r_i x T_i a = M), the in-plane force and the torsion about
# the axis give shear. Capacity: proof load (stress area x proof stress) in tension, 0.6 x that in shear, and the
# thread pull-out of the tapped material (0.5 x pi d L x shear strength of the weaker thread).
# ---------------------------------------------------------------------------------------------------------------------
STRESS_AREA = {"M2": 2.07, "M2.5": 3.39, "M3": 5.03, "M4": 8.78, "M5": 14.2, "M6": 20.1, "M8": 36.6, "M10": 58.0,
               "M12": 84.3, "#4-40": 3.9, "#6-32": 5.2, "#8-32": 9.0, "#10-24": 11.3, "#10-32": 12.9, "1/4-20": 20.5,
               "5/16-18": 33.8, "3/8-16": 50.0, "1/2-13": 91.5}
BOLT_D = {"#4-40": 2.84, "#6-32": 3.51, "#8-32": 4.17, "#10-24": 4.83, "#10-32": 4.83, "1/4-20": 6.35,
          "5/16-18": 7.94, "3/8-16": 9.53, "1/2-13": 12.7}
PROOF = {"4.6": 225.0, "4.8": 310.0, "5.6": 280.0, "5.8": 380.0, "6.8": 440.0, "8.8": 600.0, "10.9": 830.0,   # MPa,
         "12.9": 970.0, "A2-70": 450.0, "A4-80": 600.0, "SAE 5": 585.0, "SAE 8": 830.0}           # ISO 898-1 proof
# a brass heat-set insert's pull-out from a printed PLA / PETG boss, N: conservative (published pull tests of good
# installs run about twice these; a hot or skewed install, or a thin boss, loses most of it). It was reported as none.
INSERT_PULLOUT = {"M2": 200.0, "M2.5": 280.0, "M3": 400.0, "M4": 600.0, "M5": 800.0, "M6": 1000.0}
THREAD_SHEAR = {"6061-T6": 180.0, "7075-T6": 300.0, "steel": 300.0, "PLA": 25.0, "PETG": 25.0, "ABS": 20.0,
                "nylon": 25.0, "PA12-CF": 30.0,
                # wood screws: an effective withdrawal shear over the thread cylinder (conservative, across the grain)
                "softwood": 3.0, "plywood": 3.5, "hardwood": 6.0}


def bolt_report(joints: List[Dict]) -> List[Dict]:
    out = []
    for j in joints or []:
        try:
            P = np.asarray(j["at"], float)
            a = np.asarray(j["axis"], float)
            a = a / np.linalg.norm(a)
            n = len(P)
            c = P.mean(axis=0)
            r = P - c
            r = r - np.outer(r @ a, a)                              # in the joint plane
            F = np.asarray(j.get("force", (0, 0, 0)), float)
            M = np.asarray(j.get("moment", (0, 0, 0)), float) * 1000.0
            Fa = F @ a
            Fs = F - Fa * a
            Ma = M @ a
            Mp = M - Ma * a
            # tension T_i = k . r_i with sum r_i x (T_i a) = Mp  ->  (sum r_i x a r_i^T) k = Mp (least squares)
            A = sum(np.outer(np.cross(ri, a), ri) for ri in r)
            k = np.linalg.lstsq(A, Mp, rcond=None)[0]
            T = Fa / n + r @ k
            carried = sum(np.cross(ri, a * ti) for ri, ti in zip(r, T - Fa / n)) if n else np.zeros(3)
            left = float(np.linalg.norm(Mp - carried)) / 1000.0     # moment the pattern cannot take by tension
            if n < 2 or (np.linalg.matrix_rank(A) < 2 and left > 1e-3):
                left = float(np.linalg.norm(Mp)) / 1000.0 if n < 2 else left
            J = float((r ** 2).sum())
            V = [np.linalg.norm(Fs / n + (np.cross(a * Ma, ri) / J if J > 0 else 0)) for ri in r]
            size = j.get("size", "M3")
            d = BOLT_D.get(size) or float(size.lstrip("M"))
            if size not in STRESS_AREA:
                raise ValueError(f"unknown size {size!r}: use one of {sorted(STRESS_AREA)}")
            As = STRESS_AREA[size]
            grade = str(j.get("grade", "8.8"))
            if grade not in PROOF:                     # (a bare KeyError: '4.6' before)
                raise ValueError(f"unknown bolt grade {grade!r}: use one of {list(PROOF)}")
            proof = PROOF[grade] * As
            mat = j.get("tapped_in", "insert")
            L = float(j.get("engagement_mm", 1.5 * d))
            pull = 0.5 * np.pi * d * L * THREAD_SHEAR[mat] if mat in THREAD_SHEAR else \
                INSERT_PULLOUT.get(size) if mat == "insert" else None
            cap_t = min(proof, pull) if pull else proof
            sf = float(j.get("safety", 2.0))
            tmax, vmax = float(max(T.max(), 0.0)), float(max(V))
            util = max(tmax / cap_t, vmax / (0.6 * proof))
            row = {"name": j.get("name"), "bolts": n, "size": size, "tension_max_N": round(tmax, 1),
                   "compression_N": round(float(max(-T.min(), 0.0)), 1), "unresisted_moment_Nm": round(left, 3),
                   "shear_max_N": round(vmax, 1), "proof_N": round(proof), "pullout_N": round(pull) if pull else None,
                   "margin": round(1 / util, 2) if util > 0 else None, "safety": sf}
            probs = []
            if left > 0.01:
                probs.append(f"{n} bolt(s) in a line cannot carry {left:.3g} N m of bending/tilt by tension alone: the "
                             f"joint rocks or slips about them. Add a second bolt off that line, a locating pin or a "
                             f"shoulder that bears the moment")
            if util * sf > 1:
                probs += [f"bolt tension {tmax:.0f} N / shear {vmax:.0f} N against {cap_t:.0f} N "
                                   f"({'thread pull-out in ' + mat if pull and pull < proof else 'proof load'}) and "
                                   f"{0.6 * proof:.0f} N shear: margin {1 / util:.2f} < {sf:g}. Spread the bolts wider "
                                   f"(the moment arm is the pattern's radius), use more or bigger bolts, or longer engagement"]
            if probs:
                row["problems"] = probs
            out.append(row)
        except Exception as e:
            out.append({"name": j.get("name"), "error": f"{type(e).__name__}: {e}"})
    return out
