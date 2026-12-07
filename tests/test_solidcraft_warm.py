"""SolidCraft + Prometheus mode iteration speed (occ_services/scraft.py, scdesign.py): a design's warm server shared by
every harness process, the build journal that replays an unchanged prefix of a build script and undoes the engine
back to the first changed step, from_script's stale check, and the body cache by content. Skipped where solidcraft-cli
is not installed."""
import json
import os
import sys
import time

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
sys.path.insert(0, BACKEND)
bd = pytest.importorskip("build123d")
scraft = pytest.importorskip("scraft")
try:
    scraft.cli()
except scraft.SolidCraftError:
    pytest.skip("solidcraft-cli not installed", allow_module_level=True)

import scdesign                                              # noqa: E402
from scdesign import Design                                  # noqa: E402


@pytest.fixture(scope="module")
def cache(tmp_path_factory):
    """an empty cache of its own: the servers it starts are stopped at the end"""
    d = tmp_path_factory.mktemp("scraft_cache")
    old = scraft.CACHE, scdesign._STEPS, scraft.BODIES
    scraft.CACHE = d
    scraft.BODIES = d / "bodies"                             # (else a body an earlier run cached comes back from it)
    scdesign._STEPS = d / "steps"
    os.environ["SCRAFT_CACHE"] = str(d)                      # (the keeper processes read it)
    yield d
    scraft.stop_daemons()
    scraft.CACHE, scdesign._STEPS, scraft.BODIES = old
    os.environ.pop("SCRAFT_CACHE", None)


def _plate(d, boss_r=6.0, bore=True):
    d.param("T", 8)
    d.param("L", 60)
    p = d.profile("plate", [(0, 0), ("L", 0), ("L", 40), (0, 40)], 5.0, "T")
    d.fuse(p, d.cylinder(None, boss_r, 10.0, ("L / 2", 20.0, "T")))
    if bore:
        d.cut(p, d.cylinder(None, 2.5, 40.0, ("L / 2", 20.0, -5.0)))
    d.edge_break(p, 1.0, keep=lambda e: e["mid"][2] < 0.05)
    return p


def test_warm_server_is_shared_and_the_journal_replays(cache, tmp_path):
    """the same target built twice: the second build's steps are answered from the journal (no kernel work); a build
    with one changed step replays up to it, undoes the engine back there and runs the rest for real; the saved design
    is what a fresh build gives."""
    target = tmp_path / "plate.sc"
    with Design(target=target) as d:
        assert d.j is not None and d.s.http is not None    # on the warm server, with a journal
        _plate(d)
        d.save(str(target))
        s1 = dict(d.j.stats)
    assert s1["cold"] and s1["ran"] > 10 and s1["replayed"] == 0
    v1 = scraft.parts(target)["plate"].volume
    with Design(target=target) as d:                         # the same script: everything replayed
        _plate(d)
        d.save(str(target))
        s2 = dict(d.j.stats)
    assert not s2["cold"] and s2["ran"] == 0 and s2["replayed"] == s1["ran"] + s1["replayed"], s2
    with Design(target=target) as d:                         # one step changed near the end: a bigger boss
        _plate(d, boss_r=7.0)
        d.save(str(target))
        s3 = dict(d.j.stats)
    assert not s3["cold"] and s3["ran"] < s1["ran"], s3     # (the boss edited in place, or the rest run for real)
    got = scraft.parts(target)["plate"]
    fresh = tmp_path / "fresh.sc"
    with Design(target=fresh) as d:
        _plate(d, boss_r=7.0)
        d.save(str(fresh))
    ref = scraft.parts(fresh)["plate"]
    assert abs(got.volume - ref.volume) < 1e-6 * ref.volume and got.volume != pytest.approx(v1)
    assert (got - ref).volume < 1e-6 and (ref - got).volume < 1e-6


def test_a_parameter_edit_is_set_on_the_built_design_not_rebuilt(cache, tmp_path):
    """the common edit: a number in a d.param line near the top of the script. The journal keeps replaying (the
    parameter's step is kept) and sets the new expression on the finished design, as a person would in the app;
    a later edit to a feature step undoes back to it and sets the parameters again before running on."""
    target = tmp_path / "param.sc"

    def build(w, boss=6.0):
        with Design(target=target) as d:
            d.param("W", w)
            d.param("T", 8)
            p = d.profile("plate", [(0, 0), ("W", 0), ("W", 40), (0, 40)], 5.0, "T")
            d.fuse(p, d.cylinder(None, boss, 10.0, ("W / 2", 20.0, "T")))
            d.save(str(target))
            return dict(d.j.stats)
    s1 = build(60)
    s2 = build(75)                                           # W: 60 -> 75
    assert s2["ran"] == 0 and s2["params_set"] == 1 and s2["replayed"] == s1["ran"], s2
    got = scraft.parts(target)["plate"]
    assert got.bounding_box().size.X == pytest.approx(75.0, abs=1e-6)
    assert scraft.values(target)["W"] == pytest.approx(75.0)
    s3 = build(75, boss=8.0)                                 # a feature after it changes: edited in place
    assert s3["ran"] == 0 and s3.get("features_edited") == 1 and not s3["cold"], s3
    got = scraft.parts(target)["plate"]
    fresh = tmp_path / "fresh.sc"
    with Design(target=fresh) as d:
        d.param("W", 75)
        d.param("T", 8)
        p = d.profile("plate", [(0, 0), ("W", 0), ("W", 40), (0, 40)], 5.0, "T")
        d.fuse(p, d.cylinder(None, 8.0, 10.0, ("W / 2", 20.0, "T")))
        d.save(str(fresh))
    ref = scraft.parts(fresh)["plate"]
    assert abs(got.volume - ref.volume) < 1e-6 * ref.volume and (got - ref).volume < 1e-6
    s4 = build(60, boss=8.0)                                 # back to the add step's own value
    assert s4["ran"] == 0 and s4["params_set"] == 1, s4
    assert scraft.parts(target)["plate"].bounding_box().size.X == pytest.approx(60.0, abs=1e-6)


def test_parts_export_from_the_build_server_without_reopening(cache, tmp_path):
    """after a build, scraft.parts finds the design on its server (state: the saved file's mtime) and exports with
    the pose set in one batch; a pose change is one more batch. No session of this process is opened."""
    target = tmp_path / "turn.sc"
    with Design(target=target) as d:
        d.param("A", "0 deg")
        d.box("arm", (40, 10, 5), (20, 0, 2.5))
        d.move("arm", axis=(0, 0, 1), angle="A", origin=(0, 0, 0))
        d.save(str(target))
    st = scraft._daemon_state(scraft.daemon_key(target))
    assert st["design"] == str(target.resolve()) and st["mtime_ns"] == target.stat().st_mtime_ns
    before = dict(scraft._SESS)
    a0 = scraft.parts(target, A="0 deg")["arm"]
    a90 = scraft.parts(target, A="90 deg")["arm"]
    assert scraft._SESS == before                            # (no per-process CLI session was started)
    assert a0.bounding_box().max.X == pytest.approx(40.0, abs=1e-6)
    assert a90.bounding_box().max.Y == pytest.approx(40.0, abs=1e-6)
    st = scraft._daemon_state(scraft.daemon_key(target))
    assert st["params"] == {"A": "90 deg"}                   # what the server's design is set to now
    assert scraft.values(target, A="45 deg")["A"] == pytest.approx(45.0)


def test_reading_the_parts_of_a_design_with_bought_parts_keeps_the_next_build_warm(cache, tmp_path):
    """a design with a bought part: its save writes the exact shape into the .sc after SolidCraft's save (the file
    changes again). Reading its parts must still find the build's document on the server, not open the file
    there again: that replaced the document, and the next build replayed nothing (38 s instead of 3, Dec 7)."""
    target = tmp_path / "bought.sc"

    def build(w):
        with Design(target=target) as d:
            d.box("plate", (w, 20, 4), (0, 0, 2))
            d.shape("bolt", bd.Pos(0, 0, 4) * bd.Cylinder(1.5, 8))
            d.save(str(target))
            return dict(d.j.stats)
    build(40)
    assert set(scraft.parts(target)) >= {"plate", "bolt"}
    s2 = build(42)
    assert not s2["cold"] and s2["replayed"] > 0, s2


def test_from_script_rebuilds_only_when_the_script_changed(cache, tmp_path):
    script = tmp_path / "widget_build.py"
    script.write_text(
        "from scdesign import Design\n"
        "def build(out_path, connect=False, log=False):\n"
        "    d = Design(connect=connect, log=log)\n"
        "    d.param('W', 20)\n"
        "    d.box('widget', ('W', 10, 5))\n"
        "    d.save(out_path)\n"
        "    d.close()\n"
        "    return list(d.notes)\n")
    sc = scdesign.from_script(script)
    assert sc == str(tmp_path / "widget.sc") and os.path.exists(sc)
    m1 = os.stat(sc).st_mtime_ns
    assert scdesign.from_script(script) == sc and os.stat(sc).st_mtime_ns == m1   # unchanged: not built again
    assert scraft.parts(sc)["widget"].bounding_box().size.X == pytest.approx(20.0)
    time.sleep(0.02)
    script.write_text(script.read_text().replace("d.param('W', 20)", "d.param('W', 30)"))
    assert scdesign.from_script(script) == sc and os.stat(sc).st_mtime_ns != m1
    assert scraft.parts(sc)["widget"].bounding_box().size.X == pytest.approx(30.0)
    import reactive
    assert str(script.resolve()) in reactive.WATCHED         # an input of the program: an edit re-runs it


def test_bodies_unchanged_by_a_rebuild_load_from_the_content_cache(cache, tmp_path):
    """two versions of a design that differ in one body: loading the second reads only that body from STEP; the others
    come back by their content hash (this process, or the BREP kept under it on disk)."""
    target = tmp_path / "two.sc"

    def build(h):
        with Design(target=target) as d:
            d.box("a", (10, 10, 10))
            d.box("b", (20, 10, h), (40, 0, 0))
            d.box("c", (5, 5, 5), (-20, 0, 0))
            d.save(str(target))
    build(10.0)
    scraft.parts(target)
    scraft.STATS.update(rigid=0, loaded=0, same=0, brep=0)
    build(12.0)
    got = scraft.parts(target)
    assert got["b"].bounding_box().size.Z == pytest.approx(12.0)
    assert scraft.STATS["loaded"] == 1 and scraft.STATS["same"] + scraft.STATS["brep"] == 2, dict(scraft.STATS)
    scraft._REF.clear()
    scraft._BY_HASH.clear()                                  # another process: the BREPs under the hashes
    scraft.STATS.update(rigid=0, loaded=0, same=0, brep=0)
    build(13.0)
    scraft.parts(target)
    assert scraft.STATS["loaded"] == 1 and scraft.STATS["brep"] == 2, dict(scraft.STATS)


def test_daemon_off_keeps_the_per_process_session(cache, tmp_path, monkeypatch):
    monkeypatch.setattr(scraft, "DAEMON", False)
    target = tmp_path / "plain.sc"
    with Design(target=target) as d:
        assert d.j is None and d.s.http is None
        d.box("k", (1, 2, 3))
        d.save(str(target))
    assert scraft.parts(target)["k"].volume == pytest.approx(6.0)


def test_a_forked_pose_worker_exports_through_the_server(cache, tmp_path):
    """MOTION's pose workers are forked from a process that already loaded the design: each gets a client of its
    own on the shared server and exports its pose (the glass bottle's poses deadlocked once on a lock the parent
    held while it loaded, Dec 5)"""
    target = tmp_path / "pose.sc"
    with Design(target=target) as d:
        d.param("A", "0 deg")
        d.box("arm", (40, 10, 5), (20, 0, 2.5))
        d.move("arm", axis=(0, 0, 1), angle="A", origin=(0, 0, 0))
        d.save(str(target))
    scraft.parts(target, A="0 deg")
    r, w = os.pipe()
    pid = os.fork()
    if pid == 0:                                             # the worker: another pose, never seen before
        try:
            y = scraft.parts(target, A="90 deg")["arm"].bounding_box().max.Y
            os.write(w, f"{y:.3f}".encode())
        finally:
            os._exit(0)
    os.close(w)
    import select
    ready, _, _ = select.select([r], [], [], 120)
    assert ready, "the forked worker hung"
    assert os.read(r, 64) == b"40.000"
    os.waitpid(pid, 0)


def test_a_build_longer_than_the_undo_history_goes_back_by_checkpoint(cache, tmp_path):
    """SolidCraft keeps 200 undo steps; a build of ~260 changes edited near its start must still come out as a fresh
    build of the edited script (no step applied twice: the bodies and the volume match)"""
    target = tmp_path / "long.sc"

    def build(first, extra=False):
        with Design(target=target) as d:
            if extra:                                        # a new step at the start: nothing to edit in place
                d.box("z", (1, 1, 1), (-50, 0, 0))
            d.box("a", (first, 10, 10))
            for k in range(130):
                d.box(f"b{k}", (2, 2, 2), (k * 3.0, 20, 0))
                d.move(f"b{k}", translate=(0, 0, 1))
            d.save(str(target))
            return dict(d.j.stats), d.bodies()
    build(10.0)
    s2, bodies = build(12.0, extra=True)                     # a step added first: all of it again, for real
    assert s2["ran"] > 200, s2
    assert len(bodies) == 132 and len(set(bodies)) == 132   # (nothing applied twice past the undo history)
    got = scraft.parts(target)
    assert got["a"].bounding_box().size.X == pytest.approx(12.0)
    assert got["b129"].bounding_box().min.Z == pytest.approx(0.0, abs=1e-6)   # moved up once, from -1
    s3, bodies = build(12.0, extra=True)                     # and replayed whole
    assert s3["ran"] == 0 and len(bodies) == 132


def test_a_changed_feature_is_edited_in_place(cache, tmp_path):
    """a box's size changed, many steps after it unchanged: the build replays them all and edits the box's feature
    in place at save (SolidCraft rebuilds the box and what depends on it); the result is a fresh build's. With an
    edge search after the change, its reads are made for real with the history rolled back to there, and the rounds
    it picks edited in place; the result is still a fresh build's."""
    target = tmp_path / "feat.sc"

    def steps(d, w, rounded=False):
        b = d.box("plate", (w, 30, 6), (0, 0, 3))
        d.cut(b, d.cylinder(None, 3.0, 20.0, (10.0, 0.0, -5.0)))
        for k in range(40):
            d.box(f"pin{k}", (1, 1, 4), (100 + 3 * k, 0, 2))
        if rounded:
            d.edge_break(b, 1.0)

    def build(w, rounded=False, path=target):
        with Design(target=path) as d:
            steps(d, w, rounded)
            d.save(str(path))
            return dict(d.j.stats)

    def same(a, b):
        A, B = scraft.parts(a), scraft.parts(b)
        assert sorted(A) == sorted(B)
        for n in A:
            assert abs(A[n].volume - B[n].volume) < 1e-6 * max(1.0, B[n].volume), n
            assert (A[n] - B[n]).volume < 1e-6 and (B[n] - A[n]).volume < 1e-6, n
    build(50.0)
    st = build(60.0)
    assert st["ran"] == 0 and st.get("features_edited") == 1, st
    build(60.0, path=tmp_path / "fresh60.sc")
    same(target, tmp_path / "fresh60.sc")
    build(60.0, rounded=True)
    st = build(70.0, rounded=True)                           # an edge search after the change: its reads made for
    assert not st["cold"] and st.get("read_here"), st        # real at that step, the rounds it picks edited in place
    build(70.0, rounded=True, path=tmp_path / "fresh70.sc")
    same(target, tmp_path / "fresh70.sc")


def test_a_design_saved_before_stamps_is_kept_when_its_script_no_longer_builds(cache, tmp_path):
    """a committed .sc with no build stamp, whose script fails with this SolidCraft: the round goes on with the saved
    design (said in BUILD_NOTES), and does not try again for the same script; once stamped, a failure raises"""
    script = tmp_path / "old_build.py"
    script.write_text("from scdesign import Design\n"
                      "def build(out_path, connect=False, log=False):\n"
                      "    d = Design(connect=connect, log=log)\n"
                      "    d.box('k', (10, 10, 10))\n"
                      "    d.cut('k', 'nothing_by_this_name')\n"
                      "    d.save(out_path)\n")
    sc = tmp_path / "old.sc"
    with Design() as d:
        d.box("k", (10, 10, 10))
        d.save(str(sc))
    before = sc.read_bytes()
    assert scdesign.from_script(script) == str(sc) and sc.read_bytes() == before
    assert "does not build" in scdesign.BUILD_NOTES[str(sc)][0]
    import time as _t
    t = _t.time()
    scdesign.from_script(script)                             # (remembered: not tried again)
    assert _t.time() - t < 0.5
    (scraft.sidecar(sc)).mkdir(exist_ok=True)
    (scraft.sidecar(sc) / "build.key").write_text("stale\n")
    with pytest.raises(scraft.SolidCraftError):
        scdesign.from_script(script)


def test_a_changed_part_is_swapped_in_place_and_other_bodies_replay(cache, tmp_path):
    """a build123d part (d.shape) changed mid-script, with an edge search on another body after it: the part's STEP is
    swapped in its import feature and every other step replays (the other body's edges are unchanged); a box changed
    the same way with the rounded body built from it goes back and runs for real. The result is a fresh build's."""
    from build123d import Box as _Box
    target = tmp_path / "swap.sc"

    def build(w, path=target, cut_from_plate=False):
        with Design(target=path) as d:
            plate = d.box("plate", (40, 30, 6), (0, 0, 3))
            d.shape("bracket", _Box(w, 10, 10))
            other = d.box("other", (20, 20, 5), (80, 0, 2.5))
            if cut_from_plate:
                d.cut(plate, d.box(None, (w / 4, 5, 20), (0, 0, 0)))
            d.edge_break(other, 1.0)
            d.save(str(path))
            return dict(d.j.stats)
    build(20.0)
    st = build(26.0)
    assert st["ran"] == 0 and st.get("features_edited") == 1 and not st["cold"], st
    build(26.0, path=tmp_path / "fresh.sc")
    A, B = scraft.parts(target), scraft.parts(tmp_path / "fresh.sc")
    assert sorted(A) == sorted(B)
    for n in A:
        assert abs(A[n].volume - B[n].volume) < 1e-6 * max(1.0, B[n].volume), n
    assert A["bracket"].bounding_box().size.X == pytest.approx(26.0)


def test_a_moved_part_is_moved_in_place(cache, tmp_path):
    """a placed part (its STEP in its own frame, then a matrix move) placed elsewhere: the move feature is edited in
    place (SolidCraft keeps it as a translation and an axis-angle), not every step after it re-run"""
    from build123d import Box as _Box, Pos as _Pos, Rot as _Rot
    target = tmp_path / "moved.sc"

    def build(x, path=target):
        with Design(target=path) as d:
            d.shape("bracket", _Pos(x, 5, 0) * _Rot(0, 30, 90) * _Box(20, 10, 10))
            for k in range(20):
                d.box(f"pin{k}", (1, 1, 4), (100 + 3 * k, 0, 2))
            d.save(str(path))
            return dict(d.j.stats)
    build(0.0)
    st = build(7.5)
    assert st["ran"] == 0 and st.get("features_edited") == 1 and not st["cold"], st
    build(7.5, path=tmp_path / "fresh.sc")
    A, B = scraft.parts(target)["bracket"], scraft.parts(tmp_path / "fresh.sc")["bracket"]
    assert (A - B).volume < 1e-6 and (B - A).volume < 1e-6


def _foot(d, r):
    b = d.cylinder("foot", r, 20.0, (0.0, 0.0, 0.0))
    d.fuse(b, d.box(None, (10.0, 10.0, 12.0), (0.0, 0.0, 25.0)))


def _feet(target, r):
    with Design(target=target) as d:
        d.box("plate", (200.0, 80.0, 8.0), (0.0, 0.0, 40.0))
        f = d.linked("foot", _foot, r=r)
        d.place(f, "foot_left", translate=(-60.0, 0.0, 0.0))
        d.place(f, "foot_right", translate=(60.0, 0.0, 0.0))
        d.save(str(target))
        return dict(d.j.stats)


def test_a_linked_part_edited_is_read_again_not_rebuilt(cache, tmp_path):
    """a part in a design file of its own, placed twice: an edit to its build re-runs that part alone and the
    assembly reads the file again (component.update_links), both places under their own names; nothing changed:
    replayed and not saved"""
    target = tmp_path / "feet.sc"
    _feet(target, 13.0)
    v13 = scraft.parts(target)["foot_left"].volume
    s2 = _feet(target, 13.0)
    assert s2["ran"] == 0 and not s2.get("links_updated"), s2
    s3 = _feet(target, 16.0)
    assert s3["ran"] == 0 and s3.get("links_updated") == 2, s3
    P = scraft.parts(target)
    assert set(P) == {"plate", "foot_left", "foot_right"}
    assert P["foot_left"].volume > v13 * 1.3
    assert abs(P["foot_left"].volume - P["foot_right"].volume) < 1e-6 * P["foot_left"].volume
    assert P["foot_right"].bounding_box().min.X - P["foot_left"].bounding_box().min.X == pytest.approx(120.0, abs=1e-6)
