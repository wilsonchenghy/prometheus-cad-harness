# SolidCraft + Prometheus against plain Prometheus: a 5 inch FPV quad

One brief, done twice, judged from the renders and the checks: a 5 inch freestyle FPV quadcopter on a carbon plate
frame of its own, 2207 motors and 5 x 3 props from the catalogue, a 4-in-1 ESC + F405 FC stack, a 4S 1500 pack under
one strap, a 19 mm camera at 30 deg uptilt, every prop clear of the frame and the camera. No person to ask: the
requirements are written at the top of each program (every vendor number ASSUMED, to be corrected).

| | plain Prometheus | SolidCraft + Prometheus |
|---|---|---|
| program | `plain/fpv_quad.py` | `solidcraft/fpv_quad_build.py` -> `fpv_quad.sc`, `solidcraft/fpv_quad_sc.py` |
| parts | 92 (69 in the design + 23 leads and ties routed in the program) | the same |
| full tier | clean (round 6) | clean (round 2 of the SolidCraft program) |
| geometry | reference | every shared part identical (`cad_bench.sc_compare`: xor 0), but the arm junctions: R4.5 in SolidCraft (`safe_fillet`, the radius its faces take) against R6 in OCCT |
| look | `plain/look.png`, `plain/render.png` | `solidcraft/look.png`, `solidcraft/render.png` (the same picture) |

## Scores (strict, 1-10, from the renders and the checks)

| | fit | works | professional look | makeable | notes |
|---|---|---|---|---|---|
| plain | 8 | 7 | 7 | 8 | every part placed and held, leads routed and tied, FEA margin 12 on the plate; props from pcad read as blades but are coarse; the XT60 hangs 26 mm behind the plate as a real pigtail does; no VTX / receiver (IMPROVE) |
| SolidCraft + Prometheus | 8 | 7 | 7 | 8 | the same parts, the same checks, the same picture; the design opens in SolidCraft with 24 parameters and its history; the arm fillet is the radius SolidCraft's faces allow (4.5) |

## Round times (this container: 4 cores, 16 GB, on main with its compiled review renders)

| round | plain Prometheus | SolidCraft + Prometheus |
|---|---|---|
| writing the design (`fpv_quad_build.py`) | - | 20-23 s (31 s before the shape-copy fix) |
| look tier (`--look`), and a round's first look.png | 4-14 s, 5 s | 4-14 s, 5 s |
| default quick round, renders included | 24 s | 23 s |
| one dimension changed, full tier with renders | 54-58 s | 43-58 s |
| a fresh clone's first round (no caches) | - | 27 s (180 s before the mesh fix) |
| nothing the checks read changed (replayed) | 4 s | 3 s |
| rounds to full-tier clean | 6 | 2 (+1 design rebuild) |

Every iteration is under a minute in both modes. The GLB mesh angle from the pan-tilt port had taken a full round
to 137 s (plain) and a fresh clone's SolidCraft round to 180 s; see below.

## What the comparison found in the harness, fixed generally (the point of this benchmark)

- the checked runner gave a program no `__file__` (the look tier did): a program next to its `.sc` could not find it;
- `scdesign.shape` imported the same screw, nut or prop again at every place: now the same geometry, anywhere, is a
  SolidCraft copy of the first body (ms, against 3 s per 5 inch prop import), moved back through the first body's
  parametric moves and on by the rigid move between the two; exact and placed by its probe, and a library part;
- `scdesign.safe_fillet`: pcad's rule on a SolidCraft body (the radius the faces allow, the shortfall in the notes);
  a whole-set fillet that SolidCraft refused left the arms square in silence;
- `off_library` called the battery pad a bought part drawn in SolidCraft: a designed part the program does not list
  in PURCHASED is designed, whatever its name;
- `pcad.propeller(5, 3, ...)` on a 13 mm hub failed to loft (the catalogue's 5 inch prop); lofted piecewise now;
- the electrical check counted a + / - pair, or three phase leads, as separate connections (386 A average on a 4S
  pack, "the wiring loops back"); a connection's conductors are counted once, each checked against the current;
- the straight-move assembly check tried to slide zip ties and motor leads on (fixed upstream meanwhile, by name,
  ELECTRICAL cable and material: this design relies on it);
- the GLB mesh angle (main, from the pan-tilt port) came from a part's bounding box, so a swept cable, a long
  plate's holes and the whole model.glb were meshed as one big drum: a full round 36 s -> 137 s. It now follows the
  part's largest curve radius (a big drum still smooth);
- three catalogue parts the brief needs: a 30.5 mm F405 FC, a 4-in-1 ESC, a 19 mm micro camera (ASSUMED outlines).

The two programs share their requirements, declarations and wiring on purpose (one brief, one design); only where
the geometry lives differs.
