# SolidCraft parity: an SG90 parallel-jaw gripper

One brief, built twice. The brief: a parallel-jaw gripper for a small robot arm. One SG90 drives both jaws, which
open 0 to 40 mm, grip a 30 mm cube, are printed in PLA, use M3 screws and mount by four M3 holes on a 30 mm square.

- `plain/gripper.py` is plain Prometheus: a build123d program.
- `solidcraft/gripper_build.py` writes `gripper.sc` with `scdesign`, and `solidcraft/gripper_sc.py` is the harness
  program that reads it. This is the skill's "Inside SolidCraft" recipe.

Both are the same design: a housing lightened from the back, a screwed deck with two T-slots, one m1.25 z12 pinion
on the SG90 spline between two racks printed into the jaws, TPU pads and M3 heat-set inserts on the 30 mm square.
The GAP parameter (0 to 40 mm) is the MOTION input in both.

## Result

Both are clean at the full tier: no blocking feedback and no advisories. Scores are judged from the renders and
checks, out of 10.

| | fit | works | looks | makeable |
|---|---|---|---|---|
| plain Prometheus | 8 | 8 | 7 | 8 |
| SolidCraft + Prometheus | 8 | 8 | 7 | 8 |

Round times on a 4-core cloud container, after the harness fixes in this change, rebased on the first-look and
threaded-render work in main:

| | quick round after an edit | quick round, no edit | full round, cold | look |
|---|---|---|---|---|
| plain | 35 s | 9 s | 31 s | 3 s |
| SolidCraft | 25 s | 8 s | 33 s | 2 s |

The SolidCraft design build (`gripper_build.py`, run after a geometry edit) takes 43 s, down from 113 s. A pose
change in the design recomputes 3 features, not 47.

`look.png` in each folder is the `--look` render.
