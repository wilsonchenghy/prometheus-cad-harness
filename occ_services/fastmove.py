"""
``Location * shape`` without a wasted B-rep copy. build123d's ``Shape.moved`` (what ``Pos(...) * part``,
``Rot(...) * part`` and ``loc * part`` call) deep-copies the shape, which copies its whole B-rep with
``BRepBuilderAPI_Copy``, and then throws that copy away: it sets the result's geometry to
``self.wrapped.Moved(loc)``, the original's topology under a new placement. For a vendor STEP servo placed seven
times, or a board's components, the copies are most of the time a placement takes.

``install()`` replaces ``Shape.moved`` with the same steps minus the discarded copy: the same new object, every other
attribute deep-copied exactly as before (children, joints re-parented, labels, colours; provenance by reference), and
the same ``wrapped`` (``self.wrapped.Moved(loc)``). Results are identical: same geometry, same topology, same face
order. ``PROMETHEUS_FAST_MOVE=0`` turns it off.
"""
from __future__ import annotations

import copy
import os


def install() -> bool:
    if os.environ.get("PROMETHEUS_FAST_MOVE", "1") == "0":
        return False
    try:
        from build123d.geometry import Location, Plane
        from build123d.topology import shape_core
        from build123d.topology.shape_core import Shape, downcast
    except Exception:                                    # noqa: BLE001
        return False
    if getattr(Shape, "_prometheus_fast_move", False):
        return True
    tcast = getattr(shape_core, "tcast", None)
    TOPODS = getattr(shape_core, "TOPODS", None)
    orig = Shape.moved

    def moved(self, loc):
        if isinstance(loc, Plane):
            loc = loc.location
        if self._wrapped is None:
            raise ValueError("Cannot move an empty shape")
        if not isinstance(loc, Location):
            return orig(self, loc)
        cls = self.__class__
        result = cls.__new__(cls)
        w = self.wrapped
        # build123d's __deepcopy__, except that the wrapped shape is not copied: moved() replaces it right after
        memo = {id(self): result, id(w): w}
        parent = getattr(self, "parent", None)          # a child of a compound comes out detached: deep-copying its
        if parent is not None:                          # parent copied the whole tree for every child (a Pi 5's 2826
            memo[id(parent)] = None                     # coloured pieces each placed: 88 GB)
        for key, value in self.__dict__.items():
            if key in ("topo_path", "_history"):
                setattr(result, key, value)
            else:
                setattr(result, key, copy.deepcopy(value, memo))
            if key == "joints":
                for joint in result.joints.values():
                    joint.parent = result
        new = downcast(w.Moved(loc.wrapped))
        result.wrapped = tcast(TOPODS, new) if tcast is not None and TOPODS is not None else new
        return result

    moved.__doc__ = orig.__doc__
    Shape.moved = moved
    Shape._prometheus_fast_move = True
    Shape._prometheus_moved_orig = orig
    return True


def uninstall() -> None:
    """build123d's own moved() back"""
    from build123d.topology.shape_core import Shape
    if getattr(Shape, "_prometheus_fast_move", False):
        Shape.moved = Shape._prometheus_moved_orig
        Shape._prometheus_fast_move = False
