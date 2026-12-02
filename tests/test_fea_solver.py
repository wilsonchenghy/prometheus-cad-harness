"""STRUCTURE's solver choice: PARDISO when installed and sound, else the multigrid path (structure._direct_solve)."""
import numpy as np
import pytest
import scipy.sparse as sp

from occ_services import structure


def _spd(n=200):
    rng = np.random.default_rng(0)
    A = sp.random(n, n, density=0.02, random_state=0)
    A = (A + A.T + sp.eye(n) * n).tocsr()
    return A, rng.standard_normal(n)


def test_direct_solve_matches_or_steps_aside(monkeypatch):
    A, b = _spd()
    x = structure._direct_solve(A, b)
    try:
        import pypardiso  # noqa: F401
    except ImportError:
        assert x is None                                       # not installed: the caller uses the multigrid
        return
    assert x is not None and np.linalg.norm(A @ x - b) < 1e-10 * np.linalg.norm(b)


def test_forced_multigrid_and_any_failure_fall_back(monkeypatch):
    A, b = _spd()
    monkeypatch.setenv("STRUCTURE_SOLVER", "amg")
    assert structure._direct_solve(A, b) is None
    monkeypatch.delenv("STRUCTURE_SOLVER")
    pp = pytest.importorskip("pypardiso")
    monkeypatch.setattr(pp, "spsolve", lambda *a, **k: (_ for _ in ()).throw(MemoryError("cap")))
    assert structure._direct_solve(A, b) is None               # memory under the runner's cap: the multigrid
    monkeypatch.setattr(pp, "spsolve", lambda A_, b_: np.full(len(b_), np.nan))
    assert structure._direct_solve(A, b) is None               # not finite
    monkeypatch.setattr(pp, "spsolve", lambda A_, b_: np.zeros(len(b_)))
    assert structure._direct_solve(A, b) is None               # does not solve the system
