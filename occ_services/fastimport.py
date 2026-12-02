"""
Faster process start: ``import build123d`` imports scikit-learn (~1 s of its ~2.2 s) for one function,
``build123d.brep_from_stl``, which only needs ``sklearn.cluster.DBSCAN`` when it is called. ``lazy_sklearn()``, called
before build123d is imported, puts a stand-in ``sklearn.cluster`` in sys.modules: build123d's ``from sklearn.cluster
import DBSCAN`` gets a function that imports the real class on first use, and any other use of ``sklearn.cluster``
(an attribute, or ``import sklearn.cluster`` elsewhere) loads the real module then and from then on. Nothing changes
for code that uses scikit-learn; it is only imported later. ``PROMETHEUS_LAZY_SKLEARN=0`` turns it off.

    from occ_services.fastimport import lazy_sklearn
    lazy_sklearn()
    import build123d
"""
from __future__ import annotations

import importlib
import os
import sys
import types


def _real():
    """the real sklearn.cluster, put in place of the stand-in"""
    stub = sys.modules.get("sklearn.cluster")
    if isinstance(stub, _Stub):
        del sys.modules["sklearn.cluster"]
    mod = importlib.import_module("sklearn.cluster")
    parent = sys.modules.get("sklearn")
    if parent is not None:
        setattr(parent, "cluster", mod)
    return mod


class _Stub(types.ModuleType):
    def __getattr__(self, name):                          # anything but DBSCAN: the real module, from now on
        if name.startswith("__") and name.endswith("__"):
            raise AttributeError(name)
        return getattr(_real(), name)


def _dbscan(*args, **kwargs):
    return _real().DBSCAN(*args, **kwargs)


def lazy_sklearn() -> bool:
    """install the stand-in (before build123d is imported); False when it is off, sklearn is already loaded or
    missing"""
    if os.environ.get("PROMETHEUS_LAZY_SKLEARN", "1") == "0" or "sklearn.cluster" in sys.modules \
            or "build123d" in sys.modules:
        return False
    import importlib.util
    try:
        if importlib.util.find_spec("sklearn") is None:
            return False
    except (ImportError, ValueError):
        return False
    stub = _Stub("sklearn.cluster")
    stub.DBSCAN = _dbscan
    sys.modules["sklearn.cluster"] = stub
    return True
