"""Run the SolidCraft desktop app where there is no screen and no GPU (a cloud container, a CI box), for a live
co-design session: the agent drives the open app through its control port (``scraft.Session(connect=...)``) and
everyone can look at it through screenshots.

    python -m cad_bench.sc_app start DESIGN.sc [--port 7878] [--display :77]   # prints the control address
    python -m cad_bench.sc_app shot OUT.png [--port 7878]                      # the app window, through the app
    python -m cad_bench.sc_app do solid.fillet '{"body": "can", ...}' --shots DIR   # a live edit + its screenshot
    python -m cad_bench.sc_app stop

What it sets up (each piece found the hard way, Nov 27; docs/handoff/solidcraft.md, "Live"):
- a virtual X display (Xvfb);
- libxkbcommon, libxkbcommon-x11, libxcb-xkb and Mesa's software Vulkan driver (lavapipe), unpacked from their
  Debian packages into a user folder (``apt-get download``; nothing is installed system-wide), with
  ``LD_LIBRARY_PATH``, ``XKB_CONFIG_ROOT`` and ``VK_ICD_FILENAMES`` pointing at them;
- ``WGPU_BACKEND=vulkan`` (the GL path fails without EGL).
The app binary is ``$SOLIDCRAFT_APP``, ``solidcraft`` on PATH, or a source build next to the CLI. On a desktop with
a screen none of this is needed: run ``solidcraft --control 7878 design.sc`` (or turn on Preferences > Assistant >
Agents through MCP > "Let AI agents connect").
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "occ_services"))
import scraft                                                    # noqa: E402

ROOT = Path(os.environ.get("SC_APP_LIBS", Path.home() / ".cache" / "prometheus" / "sc_app"))
STATE = ROOT / "state.json"
DEBS = ["libxkbcommon0", "libxkbcommon-x11-0", "libxcb-xkb1", "xkb-data", "mesa-vulkan-drivers"]


def app_binary() -> str:
    env = os.environ.get("SOLIDCRAFT_APP")
    if env and Path(env).exists():
        return env
    found = shutil.which("solidcraft")
    if found:
        return found
    near = Path(scraft.cli()).with_name("solidcraft")
    if near.exists():
        return str(near)
    raise SystemExit("no SolidCraft app: build it (cargo build --release -p solidcraft, alone: it needs ~6 GB) or set "
                     "SOLIDCRAFT_APP")


def libs() -> dict:
    """the unpacked libraries, fetched once: the environment the app runs with"""
    root = ROOT / "root"
    lib = root / "usr" / "lib" / "x86_64-linux-gnu"
    icd = ROOT / "lvp_icd.json"
    if not (lib / "libvulkan_lvp.so").exists() or not (lib / "libxkbcommon-x11.so.0").exists():
        ROOT.mkdir(parents=True, exist_ok=True)
        dl = ROOT / "debs"
        dl.mkdir(exist_ok=True)
        got = subprocess.run(["apt-get", "download", *DEBS], cwd=dl, capture_output=True, text=True)
        if not list(dl.glob("*.deb")):                       # an empty package index: refresh it (nothing installed)
            subprocess.run(["apt-get", "update", "-qq"], capture_output=True)
            got = subprocess.run(["apt-get", "download", *DEBS], cwd=dl, capture_output=True, text=True)
        for deb in dl.glob("*.deb"):
            subprocess.run(["dpkg-deb", "-x", str(deb), str(root)], check=True)
        if not (lib / "libvulkan_lvp.so").exists():
            raise SystemExit(f"could not fetch the libraries: {got.stderr[-500:]}")
    icd.write_text(json.dumps({"ICD": {"api_version": "1.3.0", "library_path": str(lib / "libvulkan_lvp.so")},
                               "file_format_version": "1.0.1"}))
    return {"LD_LIBRARY_PATH": str(lib) + (":" + os.environ["LD_LIBRARY_PATH"] if os.environ.get("LD_LIBRARY_PATH") else ""),
            "XKB_CONFIG_ROOT": str(root / "usr" / "share" / "X11" / "xkb"),
            "VK_ICD_FILENAMES": str(icd), "WGPU_BACKEND": "vulkan"}


def _discard_autosaves_of(design: str) -> list:
    """the autosaves the app left of ``design`` (a stopped app is killed, and the next start would open on a
    "Recover unsaved design?" dialog over the model): discarded through the headless CLI, only this design's"""
    try:
        with scraft.Session() as s:
            got = s.execute("doc.recovery_list") or {}
            mine = [d["id"] for d in got.get("designs") or []
                    if Path(str(d.get("path", ""))).resolve() == Path(design).resolve()]
            for i in mine:
                s.execute("doc.recovery_discard", id=i)
            return mine
    except Exception:
        return []


def start(design: str, port: int = 7878, display: str = ":77", wait: float = 120.0) -> dict:
    _discard_autosaves_of(design)
    env = dict(os.environ)
    env.update(libs())
    env["DISPLAY"] = display
    ROOT.mkdir(parents=True, exist_ok=True)
    xvfb = None
    if subprocess.run(["pgrep", "-f", f"Xvfb {display}"], capture_output=True).returncode != 0:
        xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", "1600x1000x24"], stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, start_new_session=True)
        time.sleep(1.5)
    log = open(ROOT / "app.log", "w")
    app = subprocess.Popen([app_binary(), "--control", str(port), "--new-instance", str(Path(design).resolve())],
                           env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                           cwd=str(Path(design).resolve().parent))
    t0 = time.time()
    while time.time() - t0 < wait:                           # ready when the control channel answers
        if app.poll() is not None:
            raise SystemExit(f"the app exited ({app.returncode}): {(ROOT / 'app.log').read_text()[-1500:]}")
        try:
            with scraft.Session(connect=f"127.0.0.1:{port}", timeout=20) as s:
                s.call("version")
            break
        except Exception:
            time.sleep(2)
    else:
        raise SystemExit("the app did not answer on its control port")
    st = {"app": app.pid, "xvfb": xvfb.pid if xvfb else None, "port": port, "display": display, "design": design}
    STATE.write_text(json.dumps(st))
    return st


def shot(out: str, port: int = 7878) -> str:
    with scraft.Session(connect=f"127.0.0.1:{port}") as s:
        r = s.call("screenshot")
    Path(out).write_bytes(base64.b64decode(r["images"][0]))
    return out


def do(command: str, params: dict, port: int = 7878, shots: str = None, label: str = None, settle: float = 2.0) -> dict:
    """One live co-design step: run ``command`` (a SolidCraft command id, e.g. ``solid.fillet``) in the open app
    and, with ``shots`` (a folder), save the app window afterwards as the next numbered screenshot
    (``003_rim_round.png``), so every edit the agent makes leaves a picture to show the person. Also appends the
    step to ``shots/steps.json``. Returns {"result", "seconds", "shot"}."""
    t0 = time.time()
    with scraft.Session(connect=f"127.0.0.1:{port}", timeout=600) as s:
        res = s.execute(command, **params)
    out = {"command": command, "params": params, "result": res, "seconds": round(time.time() - t0, 1)}
    if shots:
        d = Path(shots)
        d.mkdir(parents=True, exist_ok=True)
        n = len(list(d.glob("[0-9][0-9][0-9]_*.png"))) + 1
        stem = "".join(c if c.isalnum() else "_" for c in (label or command)).strip("_")[:40] or "step"
        time.sleep(settle)                               # (the app draws the change on its next frames)
        out["shot"] = shot(str(d / f"{n:03d}_{stem}.png"), port)
        log = d / "steps.json"
        steps = json.loads(log.read_text()) if log.exists() else []
        steps.append({k: v for k, v in out.items() if k != "result"} | {"label": label})
        log.write_text(json.dumps(steps, indent=1, default=str))
    return out


def stop():
    if not STATE.exists():
        return
    st = json.loads(STATE.read_text())
    for k in ("app", "xvfb"):                       # (the app keeps running on SIGTERM: then SIGKILL)
        pid = st.get(k)
        if not pid:
            continue
        for sig in (15, 9):
            try:
                os.kill(pid, sig)
            except OSError:
                break
            for _ in range(30):
                try:
                    os.kill(pid, 0)
                except OSError:
                    break
                time.sleep(0.1)
            else:
                continue
            break
    STATE.unlink()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("start")
    a.add_argument("design")
    a.add_argument("--port", type=int, default=7878)
    a.add_argument("--display", default=":77")
    b = sub.add_parser("shot")
    b.add_argument("out")
    b.add_argument("--port", type=int, default=7878)
    c = sub.add_parser("do", help="one live edit in the open app, then a numbered screenshot")
    c.add_argument("command", help="a SolidCraft command id, e.g. solid.fillet")
    c.add_argument("params", nargs="?", default="{}", help="its parameters as JSON")
    c.add_argument("--port", type=int, default=7878)
    c.add_argument("--shots", default=None, help="folder for the numbered screenshots (and steps.json)")
    c.add_argument("--label", default=None)
    sub.add_parser("stop")
    o = ap.parse_args(argv)
    if o.cmd == "start":
        st = start(o.design, o.port, o.display)
        print(f"SolidCraft is up: control 127.0.0.1:{st['port']} (scraft.Session(connect='127.0.0.1:{st['port']}')), "
              f"display {st['display']}")
    elif o.cmd == "shot":
        print(shot(o.out, o.port))
    elif o.cmd == "do":
        r = do(o.command, json.loads(o.params), o.port, o.shots, o.label)
        print(json.dumps({k: v for k, v in r.items() if k != "params"}, default=str)[:2000])
    else:
        stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
