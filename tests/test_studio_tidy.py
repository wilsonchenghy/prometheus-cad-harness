"""studio_view.tidy: finished versions shed their check scratch, old versions and old cache files go, the newest
version, an edited copy's program and the downloaded libraries stay"""
import json
import os
import time

from cad_bench import studio_view as sv


def _version(out, n, status="done"):
    v = out / "versions" / f"v{n:04d}"
    (v / "checks").mkdir(parents=True)
    (v / "meta.json").write_text(json.dumps({"status": status}))
    (v / "part.glb").write_bytes(b"g" * 1000)
    (v / "checks" / "part.glb").write_bytes(b"x" * 1000)
    (v / "checks" / "model.step").write_text("ISO-10303-21;\n" * 500)
    return v


def _age(path, days):
    t = time.time() - days * 86400
    for f in [path] + list(path.rglob("*")):
        os.utime(f, (t, t))


def test_tidy(tmp_path):
    home, cache, src = tmp_path / "home", tmp_path / "cache", tmp_path / "d.py"
    src.write_text("parts = {}")
    out = home / "d"
    (out / "view").mkdir(parents=True)
    (out / "d.py").write_text("parts = {}")
    (out / "source.txt").write_text(str(src))
    for n in range(1, 6):
        _version(out, n)
    (out / "view" / "state.json").write_text(json.dumps({"current": 5}))
    (cache / "glbmesh").mkdir(parents=True)
    (cache / "glbmesh" / "old.bin").write_bytes(b"o" * 1000)
    (cache / "parts" / "datasheets").mkdir(parents=True)
    (cache / "parts" / "datasheets" / "a.pdf").write_bytes(b"p" * 1000)
    _age(home, 2)
    _age(cache / "glbmesh", 40)
    _age(cache / "parts", 40)

    r = sv.tidy(cap_mb=100, days=30, keep=3, home=home, cache=cache)
    vers = sorted(p.name for p in (out / "versions").iterdir())
    assert vers == ["v0003", "v0004", "v0005"], vers             # (keep 3)
    v5 = out / "versions" / "v0005"
    assert (v5 / "part.glb").exists() and not (v5 / "checks" / "part.glb").exists()
    assert (v5 / "checks" / "model.step.gz").exists() and not (v5 / "checks" / "model.step").exists()
    assert not (cache / "glbmesh" / "old.bin").exists()           # (40 days old)
    assert (cache / "parts" / "datasheets" / "a.pdf").exists()    # (a library: kept)
    assert r["freed_mb"] >= 0

    sv.tidy(cap_mb=0, days=30, keep=3, home=home, cache=cache)    # (over the cap: the unedited copy goes)
    assert not out.exists()
