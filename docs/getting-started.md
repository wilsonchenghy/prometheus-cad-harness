# Getting started: a design in the viewer in 10 commands

From a clean checkout to a design open in your browser: you draw feedback on the model, the program is edited, and
the page shows the rebuilt, re-checked version. About 3 minutes to install and 20 s for the first build.

```bash
# 1-2. Install (a .venv in the clone, every package in one resolve)
bash install.sh
source .venv/bin/activate

# 3. Is everything there? (says what is missing and how to get it; exit 1 = a required piece is missing)
python -m cad_bench.doctor
#    (add --prewarm to build the examples once, ~1 min: a first build of the leader arm then takes 10 s, not 50)

# 4. A design to work on: a copy of the phone stand (18 parts, a kickstand that moves)
cp cad_bench/projects/phone_stand.py my_stand.py

# 5. Build it once from the command line: the look tier takes seconds
#    (drop --look for the quick tier: every check, ~20 s)
python -m cad_bench.agent_build my_stand.py out/stand --look

# 6. Open it in the viewer. It rebuilds on every save of my_stand.py.
python -m cad_bench.studio_view my_stand.py out/stand
#    In the page: pick the circle tool, drag around a part, type the change, press "Send to agent".

# 7. (another terminal, same venv) Read the feedback the way the agent does: text, marked parts, images
python -m cad_bench.studio_view next out/stand

# 8. Make the change: by hand, or let your agent do it. The viewer rebuilds v0002 on save.
sed -i.bak 's/^FOOT_R = 3.0 /FOOT_R = 4.0 /' my_stand.py

# 9. Close the feedback with what changed. It shows in the page's Feedback tab.
python -m cad_bench.studio_view done out/stand fb_0001 "FOOT_R 3 -> 4 mm"

# 10. Only if you change the harness itself: its tests
python -m cad_bench.selftest              # the smoke set, about a minute
python -m pytest -q tests                 # the fast tier, under a minute
python -m pytest -q tests --all           # everything (the slow tests in tests/slow_tests.txt too), ~6 min
```

| The circle drawn, the note typed (step 6) | The rebuilt version after the save (step 8) |
|---|---|
| ![drawn](img/drawn.jpg) | ![rebuilt](img/rebuilt.jpg) |

## Notes

- **The gallery.** `python -m cad_bench.studio_view` with no program opens the examples in `cad_bench/projects/`.
  A click copies the design into `~/prometheus_studio/<name>/` and opens its viewer; edit that copy freely.
- **No API key needed** to build, check and view programs. `ANTHROPIC_API_KEY` in `.env` is only for the viewer's
  "Apply with AI" button, which edits the program from your note itself.
- **Renders** (`agent_build` without `--look`, `python -m cad_bench.pbr_render prog.py out.png`) use Mitsuba 3. If the
  doctor shows only `scalar_rgb`, install LLVM (`brew install llvm` / `apt install llvm`) for much faster renders.
- **Headless machine:** `studio_view ... --no-open` prints the address instead of opening a browser.
- **Programs that import their own helper files** should build paths from `pcad.__file__` or an absolute path, not
  `__file__`, which the quick-tier runner does not define. See any `cad_bench/projects/*` program.
- **On a Mac with Apple silicon**, use an arm64 Python: an Intel one under Rosetta has no `mujoco` wheel.
