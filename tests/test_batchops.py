"""occ_services/batchops: boolean chains in loops batched into one boolean, with the program's meaning kept"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))

import batchops  # noqa: E402


def run(code):
    """the program run as written and as rewritten: (namespace as written, namespace rewritten, loops rewritten)"""
    ns0 = {}
    exec(compile(code, "<t>", "exec"), ns0)
    ns1 = batchops.install({})
    tree, n = batchops.rewrite(code)
    exec(compile(tree if n else code, "<t>", "exec"), ns1)
    return ns0, ns1, n


def stats(s):
    b = s.bounding_box()
    return (round(s.volume, 4), round(s.area, 4), tuple(round(v, 4) for v in (b.min.X, b.min.Y, b.max.X, b.max.Z)),
            len(s.faces()), len(s.edges()), len(s.solids()), s.is_valid)


def test_holes_cut_in_one_boolean_give_the_same_part():
    code = ("from build123d import *\nbody = Box(100, 60, 10)\nfor i in range(8):\n    for j in range(4):\n"
            "        h = Pos(-40 + 11 * i, -20 + 13 * j, 0) * Cylinder(2, 20)\n        body -= h\n"
            "plate = Box(50, 50, 5)\nfor k in range(6):\n    plate = plate + Pos(-20 + 8 * k, 0, 5) * Box(3, 40, 4)\n")
    ns0, ns1, n = run(code)
    assert n == 2
    assert stats(ns0["body"]) == stats(ns1["body"]) and stats(ns0["plate"]) == stats(ns1["plate"])
    assert not any(k.startswith("__prom_acc") for k in ns1)


def test_numbers_lists_and_strings_keep_their_meaning():
    code = ("t = 0\nxs = []\ns = ''\nfor i in range(5):\n    t += i\n    xs += [i]\n    s += str(i)\n"
            "q = 10\nfor i in range(3):\n    q = q - i\n")
    ns0, ns1, n = run(code)
    assert (ns0["t"], ns0["xs"], ns0["s"], ns0["q"]) == (ns1["t"], ns1["xs"], ns1["s"], ns1["q"])


def test_a_tool_moved_in_place_after_use_is_cut_where_it_was():
    code = ("from build123d import *\nbody = Box(100, 20, 10)\nh = Cylinder(2, 20)\nfor x in (-30, 0, 30):\n"
            "    h.locate(Location((x, 0, 0)))\n    body -= h\n")
    ns0, ns1, n = run(code)
    assert n == 1 and stats(ns0["body"]) == stats(ns1["body"])


def test_continue_zero_iterations_and_a_mixed_start():
    code = ("from build123d import *\nbody = Box(60, 20, 10)\nfor x in (-20, -10, 0, 10, 20):\n    if x == 0:\n"
            "        continue\n    body -= Pos(x, 0, 0) * Cylinder(2, 20)\nempty = Box(5, 5, 5)\nfor x in ():\n"
            "    empty -= Box(1, 1, 1)\nacc = Part()\nfor x in (0, 10, 20):\n    acc += Pos(x, 0, 0) * Box(5, 5, 5)\n")
    ns0, ns1, n = run(code)
    assert n == 3
    for k in ("body", "empty", "acc"):
        assert stats(ns0[k]) == stats(ns1[k]), k


def test_loops_that_read_the_name_are_left_alone():
    code = ("from build123d import *\nbody = Box(60, 20, 10)\nvols = []\nfor x in (-20, 0, 20):\n"
            "    body -= Pos(x, 0, 0) * Cylinder(2, 20)\n    vols.append(body.volume)\n"
            "for x in (1, 2):\n    body -= Pos(x, 0, 0) * Cylinder(1, 20)\n    break\n")
    ns0, ns1, n = run(code)
    assert n == 0 and ns0["vols"] == ns1["vols"]


def test_select_history_turns_it_off_and_errors_are_the_programs_own():
    _, n = batchops.rewrite("from build123d import *\nb = Box(1, 1, 1)\nfor i in range(2):\n    b -= Box(.1, .1, 2)\n"
                            "e = b.edges(Select.LAST)\n")
    assert n == 0
    code = "from build123d import *\nb = Box(10, 10, 10)\nfor v in (Box(1, 1, 1), 3):\n    b -= v\n"
    errs = []
    for k in (0, 1):
        try:
            run(code) if k else exec(compile(code, "<t>", "exec"), {})
        except Exception as e:                   # noqa: BLE001
            errs.append(type(e))
    assert len(errs) == 2 and errs[0] == errs[1]


def test_straight_runs_are_batched_and_a_function_reading_the_part_is_respected():
    code = ("from build123d import *\nbody = Box(60, 40, 10)\nbody -= Pos(-20, 0, 0) * Cylinder(2, 20)\n"
            "body -= Pos(0, 0, 0) * Cylinder(2, 20)\nbody -= Pos(20, 0, 0) * Cylinder(2, 20)\n"
            "def top():\n    return Pos(0, 0, body.bounding_box().max.Z) * Box(5, 5, 5)\n"
            "body += Box(10, 10, 30)\nbody += top()\n")
    ns0, ns1, n = run(code)
    assert n == 1 and stats(ns0["body"]) == stats(ns1["body"])


def test_nothing_changes_inside_try_or_for_a_global():
    code = ("from build123d import *\nb = Box(10, 10, 10)\ntry:\n    b -= Box(1, 1, 20)\n    b -= Box(20, 1, 1)\n"
            "except Exception:\n    pass\ndef f():\n    global b\n    b -= Box(2, 2, 20)\n    b -= Box(20, 2, 2)\nf()\n")
    ns0, ns1, n = run(code)
    assert n == 0 and stats(ns0["b"]) == stats(ns1["b"])


def test_a_solid_that_a_chain_turns_into_a_part_stays_a_part():
    """ARM7: a link (a Solid) fused with a cradle it does not touch yet, then the bridge that joins them: the chain
    ends a Part, one boolean of all three would end a Solid (and the joint check read the two differently)"""
    code = ("from build123d import *\nlink = Solid.make_box(10, 10, 10)\nlink += Pos(30, 0, 0) * Solid.make_box(10, 10, 10)\n"
            "link += Pos(5, 0, 0) * Solid.make_box(30, 4, 4)\n")
    ns0, ns1, n = run(code)
    assert type(ns0["link"]) is type(ns1["link"]) and stats(ns0["link"]) == stats(ns1["link"])


def test_a_loop_that_can_return_early_is_left_alone():
    code = ("from build123d import *\ndef f(n):\n    b = Box(50, 10, 10)\n    for x in range(5):\n"
            "        b -= Pos(-20 + 10 * x, 0, 0) * Cylinder(2, 20)\n        if x == n:\n            return b\n    return b\n"
            "r = f(2)\n")
    ns0, ns1, n = run(code)
    assert n == 0 and stats(ns0["r"]) == stats(ns1["r"])


def test_fastmove_places_shapes_as_build123d_does():
    """occ_services/fastmove: Location * shape without the B-rep copy moved() throws away; same geometry, topology
    order, type, label and children"""
    import build123d as bd
    import fastmove
    import numpy as np
    from fastmesh import tessellate
    shapes = [bd.Box(10, 20, 30) - bd.Cylinder(3, 40), bd.Compound(children=[bd.Box(1, 1, 1), bd.Pos(5, 0, 0) * bd.Sphere(1)])]
    shapes[0].label = "plate"
    loc = bd.Pos(3, -4, 5) * bd.Rot(10, 20, 30)
    want = [loc * s for s in shapes]
    assert fastmove.install()
    try:
        got = [loc * s for s in shapes]
    finally:
        fastmove.uninstall()
    for a, b in zip(want, got):
        assert type(a) is type(b) and a.label == b.label and len(a.children) == len(b.children)
        (va, ta), (vb, tb) = tessellate(a, 0.1, 0.2), tessellate(b, 0.1, 0.2)
        assert np.allclose(va, vb) and np.array_equal(ta, tb)


def test_fastmove_moves_a_child_without_copying_its_siblings():
    """a piece of a compound placed on its own (a catalogue board's coloured pieces in the renderer) comes out
    detached: deep-copying its parent copied every sibling once per piece (a Pi 5's 2826 pieces: out of memory)"""
    import build123d as bd
    import fastmove
    kids = [bd.Pos(i, 0, 0) * bd.Box(0.5, 0.5, 0.5) for i in range(50)]
    whole = bd.Compound(children=kids)
    assert fastmove.install()
    try:
        got = kids[3].moved(bd.Location((0, 0, 10)))
    finally:
        fastmove.uninstall()
    assert got.parent is None and kids[3].parent is whole and len(whole.children) == 50
    assert abs(got.center().Z - kids[3].center().Z - 10) < 1e-9
