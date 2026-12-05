# SolidCraft parity: a desk pan-tilt camera head

The same brief designed twice, under the same loop, to the full tier clean: a desk pan-tilt head for a Raspberry Pi
Camera Module 2 on two SG90s (pan +-90 deg, tilt -30..+60 deg, PLA, stable on a desk without screws).

- `plain/pantilt.py`: plain Prometheus (build123d).
- `solidcraft/pantilt_build.py` writes `solidcraft/pantilt.sc` with `scdesign`; `solidcraft/pantilt_sc.py` is the
  harness program that takes every part from the design and routes the cables from the pose (the skill's "Inside
  SolidCraft" recipe).

Rounds: `python -m cad_bench.agent_build <program> out/ [--look | --full]` (SolidCraft: `SOLIDCRAFT_CLI` set).

## Judged from the renders and the checks (1-10)

| | plain Prometheus | SolidCraft + Prometheus |
|---|---|---|
| fit (parts mate, nothing overlaps, every pose) | 8 | 8 |
| works (motion, actuators, bearing load, stability, electrical, FEA all pass) | 8 | 8 |
| professional look | 6 | 6 |
| makeable (3 flat-printed parts, catalogue bought parts, driver access) | 8 | 8 |

`python -m cad_bench.sc_compare plain/pantilt.py solidcraft/pantilt.sc` at two poses: 19 of 19 shared parts match
(the three cables are routed in the programs, not in the design). The camera fork differs by 1.8 mm3: OCCT's
edge break fell back on 4 of its 20 edges, SolidCraft rounded all 20, so the SolidCraft part is the better finished
one. Mass 458.2 g against 458.3 g. The looks (`look.png` in each folder) are the same picture.

## Round times (4 cores, 15 GB)

| round | plain | SolidCraft |
|---|---|---|
| design build (`pantilt_build.py`, once) | - | 27 s |
| look tier | 13 s cold, 4 s warm | 8 s cold, 5 s warm |
| quick tier | 25-31 s | 42 s (its first export of the bodies), then 42 s |
| full tier | 42-70 s | 42 s (62 s from a fresh clone: the sidecar rebuilt from the design) |
| first round before the fixes below | 190 s | failed (no `__file__`) |

## What the harness got out of it (the fixes in this PR)

1. **Render phase 124 s -> 16 s a round, every mode.** `numba` was not in `requirements.txt`, so the mesh renderer's
   compiled kernels never ran and every view (drawing, six-view sheet, colour views, close-ups) was a per-triangle
   Python loop. It is now a requirement and the doctor lists it.
2. **A SolidCraft program can find its design beside it.** The runner executed programs without `__file__`, so
   `os.path.join(os.path.dirname(__file__), "NAME.sc")` was a NameError in the quick and full tiers (the look tier
   gave it). The build now passes the program's path into the runner's job (`program_file`) and the program gets
   `__file__` in the main run, the memo re-run and the forked MOTION poses.
3. **Big smooth bodies rendered as prisms.** The GLB export meshed every part without B-spline faces at an angular
   deflection of 0.3 rad (17 deg facets), and build123d's linear deflection is relative, so it never limited a large
   cone or cylinder. The SolidCraft base (all analytic faces) came out a 21-sided prism while its build123d twin
   drew smooth only because one of its fillets happened to be a B-spline. The angle now follows the part's size (a
   chord sagitta under 0.08 mm on its largest radius, capped at 0.3 rad).
4. **A SolidCraft design is whole on a fresh clone.** The exact shapes of bought parts OCCT cannot read back from
   STEP (the 6808 bearing) lived only in the `.sc.parts/` sidecar, which is a cache the gallery does not commit:
   without it the bearing read back invalid, the camera board lost its placement, and the fallback (SolidCraft's
   0.01 mm tessellation of the bearing) ran the checks out of memory in 10 minutes. `scdesign.save` now writes those
   BREPs and `meta.json` into the `.sc` archive too (SolidCraft ignores the extra entries), the sidecar is refilled
   from it on first use, and a placed part's own-frame shape is derived from its recorded placement when missing.
   A STEP read-back that is still unsound is no longer trusted: the body is loaded as SolidCraft exports it.
