# SolidCraft parity: a 4-DOF desk arm

Brief: a 4-DOF desktop robot arm on STS3215 servos, 350 mm reach, 300 g payload, every joint held on both sides,
cables routed inside, a base with an ESP32 controller board, PLA / PETG and M3. With no person to ask, the
requirements at the top of each program are written for the common hobby build: a 220 mm FDM printer, PETG, a 12 V 5 A
wall adapter, the SO-101 price class.

The same brief was designed twice, from blank files:

| Folder | Mode | Files |
|---|---|---|
| `plain/` | plain Prometheus | `arm.py` (build123d) |
| `solidcraft/` | SolidCraft + Prometheus, as the skill's "Inside SolidCraft" section says | `arm_build.py` writes `arm.sc`; `arm_sc.py` is the harness program |

Both end with the full tier clean (no blocking item, no advisory). `look.png` in each folder is the look tier's sheet.

## Judged from the renders and the checks (1-10)

| | Fit | Works | Professional look | Makeable |
|---|---|---|---|---|
| plain | 8 | 8 | 7 | 8 |
| SolidCraft + Prometheus | 8 | 8 | 7 | 8 |

- **Fit:** both hit 350 mm reach, hold 300 g at full reach at 50 % of stall on the shoulder, and keep every cable and
  plug clear over the whole MOTION range.
- **Works:** every joint is an STS3215 fork on its horn and idler horn with a U-channel holder. The bus runs inside the
  box beams. The ESP32 is cradled with its USB port reachable. The yaw cable has a measured service loop.
- **Look:** the same palette and silhouette. The SolidCraft beams have flat sides with R4 long edges instead of a
  loft, and 2 seam edges per link stay sharp where SolidCraft's fillet refuses them (the build lists them).
- **Makeable:** every printed part fits the bed, and the assembly check finds a straight-move build order.

## Round times (wall clock, this 4-core cloud machine)

| Step | plain | SolidCraft + Prometheus |
|---|---|---|
| look tier (`--look`) | 11 s | 6 s |
| geometry rebuild (`arm_build.py`) | in the round | 280 s, now 88-93 s |
| quick round, warm, geometry unchanged | 95 s | 39 s |
| full round, the last one (rebased on main, cold caches) | 130 s | 145 s |
| first look inside a round (main's) | 17 s | 28 s |
| render step of a round | 322 s, now 15 s (numba) | 16 s |

Plain took 9 rounds to a clean full tier; SolidCraft + Prometheus took 7 rounds and 5 rebuilds.

## Harness fixes this benchmark found

- **numba** (main made it a requirement while this ran): without it the review renders fell back to a Python
  rasterizer, 322 s a round against 15 s.
- **SolidCraft edge breaking is error-guided.** SolidCraft names the edge it refuses. That edge is set aside and the
  rest retried, then the remaining edges are tried one at a time, with the tangent chain and without it. Blind
  bisection had cost 218 attempts and 234 s per build.
- **`Design.shape(..., edge_break=r)`** brings a pcad piece in already rounded by `pcad.edge_break`, the rounding
  plain Prometheus gives it and SolidCraft's kernel refuses once the piece is joined.
- **A posed SolidCraft body that reads back invalid is mended.** OCCT's ShapeFix is applied, and the result is kept
  only when it is sound and the same volume. The posed forearm failed the validity check while the same body at the
  zero pose passed.
- **Assembly check:**
  - its axes come from the program's ROOT, not from the part with the biggest box (a link posed reaching out);
  - declared bench sub-assemblies (ASSEMBLY's nested lists, which its own advice asks for) are checked in their own
    parts' frames;
  - a panel part's nut and declared cables do not trap a part.
- **Pass-through check:** a cable leaving a part its ELECTRICAL wire says it runs "through" is declared, not an exposed
  lump. A flat-sided beam showed this where a lofted one had hidden it.

## What is left

- **A geometry edit in SolidCraft mode costs a rebuild of 88-93 s:**
  - about 30 s is SolidCraft's own joins of the STS3215 forks and holders into the links (10 s each);
  - about 25 s is fillet attempts;
  - 6 s is STEP inserts.

  Plain Prometheus rebuilds only the changed booleans, a few seconds. An incremental `arm_build.py`, replaying only
  the features after the edit, is the next speed step.
- **Two seam edges per link stay sharp** in SolidCraft mode: its fillet refuses them where plain Prometheus rounds
  them.
