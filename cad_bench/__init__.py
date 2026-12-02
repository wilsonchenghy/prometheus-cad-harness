import os as _os
import sys as _sys

# MUJOCO_GL=osmesa / egl are Linux renderers: on macOS mujoco refuses them ("invalid value for environment variable
# MUJOCO_GL"), which broke the documented flight / rocket / balance commands there; the Mac's own (cgl) is used instead
if _sys.platform == "darwin" and _os.environ.get("MUJOCO_GL", "").lower() in ("osmesa", "egl"):
    print(f"[cad_bench] MUJOCO_GL={_os.environ['MUJOCO_GL']} is a Linux renderer: using the macOS default",
          file=_sys.stderr)
    del _os.environ["MUJOCO_GL"]
