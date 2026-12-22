"""Show a design in the SolidCraft app as it is NOW: `python -m cad_bench.show_sc DESIGN.sc`.

Opening a design the app already has open only brings the old window forward - the user saw a version from rounds
ago and took it for the current one (Dec 9, the owner: "make sure the user sees the right one, it is the harness's
responsibility"). So each show opens a fresh snapshot: a copy of the saved design beside it, DESIGN.view-<HHMMSS>.sc (its
linked parts resolve as the original's), the newest three kept. Edits the user makes in a snapshot
stay in it: say so when asking them to look."""
import os
import subprocess
import sys
import time
from pathlib import Path

APP = os.environ.get("SOLIDCRAFT_APP", str(Path.home() / "Applications" / "SolidCraft.app"))


def snapshot(design: str) -> Path:
    import shutil
    src = Path(design).resolve()
    # (beside the original, a plain copy: its linked parts then resolve from the same folder as the original's do -
    #  a snapshot in a folder of its own made SolidCraft ask "linked files in other folders - load them?", Dec 9)
    dest = src.with_name(f"{src.stem}.view-{time.strftime('%H%M%S')}.sc")
    shutil.copy2(src, dest)
    old = sorted(src.parent.glob(f"{src.stem}.view-*.sc"), key=lambda p: p.stat().st_mtime)[:-3]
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
