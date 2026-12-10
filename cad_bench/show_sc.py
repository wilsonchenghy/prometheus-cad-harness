"""Show a design in the SolidCraft app as it is NOW: `python -m cad_bench.show_sc DESIGN.sc`.

Opening a design the app already has open only brings the old window forward - the user saw a version from rounds
ago and took it for the current one (Dec 9, the owner: "make sure the user sees the right one, it is the harness's
responsibility"). So each show opens a fresh snapshot: SolidCraft's own file.copy of the saved design (its linked
parts re-pointed) into DESIGN.sc.view/<name>_<HHMMSS>.sc, the newest three kept. Edits the user makes in a snapshot
stay in it: say so when asking them to look."""
import os
import subprocess
import sys
import time
from pathlib import Path

APP = os.environ.get("SOLIDCRAFT_APP", str(Path.home() / "Applications" / "SolidCraft.app"))


def snapshot(design: str) -> Path:
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "occ_services"))
    import scdesign
    src = Path(design).resolve()
    vdir = src.with_name(src.name + ".view")
    vdir.mkdir(exist_ok=True)
    dest = vdir / f"{src.stem}_{time.strftime('%H%M%S')}.sc"
    d = scdesign.Design()
    d.run("file.copy", path=str(src), destination=str(dest))
    old = sorted(vdir.glob(f"{src.stem}_*.sc"), key=lambda p: p.stat().st_mtime)[:-3]
    for p in old:                                    # (the newest three kept)
        try:
            p.unlink()
        except OSError:
            pass
    return dest


def main(argv) -> int:
    dest = snapshot(argv[0])
    subprocess.run(["open", "-a", APP, str(dest)], check=False)
    print(f"opened {dest} (a snapshot of {argv[0]} as saved now)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
