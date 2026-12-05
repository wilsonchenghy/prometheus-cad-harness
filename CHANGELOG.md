# Changelog

## Unreleased

- The GLB mesh angle follows a part's largest curve radius, not its size: from a part's bounding box a swept cable, a
  long plate's holes and the whole model.glb were meshed as one big drum (~105 facets on every small circle). The 5
  inch quad's full round with renders 137 s -> 54 s, a fresh clone's SolidCraft round 180 s -> 27 s.
- Bought parts look like the product: the QDD actuators (and the AK60-6's drawn fallback), the NEMA 17, the FPV
  motors, the GL30, the RC wheel and the N20 carry the features that make each recognisable (machined grooves, cooling
  fins, flats between ears, chamfered flange steps, centre boss, rear cover screws, label, XT30 / JST / screw-terminal
  connectors, laminations, copper windings, brass gear train) as solids in their real colours, inside the same
  envelope, holes and frames. Each part builds in milliseconds after its first build (memory and disk cache). The
  quick `--look` render and its GLB show each solid's own colour when `COLORS` does not name the part, and SolidCraft
  gets the colours per solid (the catalogue, `scdesign.Design.shape`, `scraft.paint` / `scraft.parts`). Before / after
  renders in docs/renders/parts.
- Seven quasi-direct-drive actuators in the bought-parts library, drawn from the makers' datasheets and drawings
  (CubeMars AK70-10, AK80-9, AK10-9; Unitree GO-M8010-6; MyActuator RMD-X8, RMD-X6; Steadywin GIM8108-8), with
  their ratings for the ACTUATORS check, their colours in renders, and in the SolidCraft catalogue by code
  (docs/actuators.md). The AK60-6's numbers checked against its 2D drawing.
- A round writes `look.png` (the look tier's five views) as soon as the runner has exported the geometry, before the
  checks and the review sheets, and prints its path first: a wrong shape is seen seconds in.
- `numba` is a requirement again: the review renders' z-buffer is compiled (the robot dog's review sheets 565 s -> 15 s);
  the sheets draw in threads, the hole table is computed once a mesh, the PDF sheet no longer draws a throw-away first
  drawing. `doctor` lists numba.
- A warm job whose worker died with its server (a pool child kept its pipes open) no longer holds the round for ever.
- SolidCraft + Prometheus mode at parity with plain Prometheus on a 5 inch FPV quad
  (`cad_bench/benchmarks/sc_parity/drone/`): the checked runner gives a program its `__file__` (a program finds its
  `.sc` beside it); `scdesign.shape` copies a repeated bought part instead of importing its STEP again (the quad's
  design builds in 22 s, from 31); `scdesign.safe_fillet` rounds what the faces allow, as pcad's; copies of library
  bodies count as library parts. Checks: a connection's conductors (a + / - pair, three phase leads) are counted
  once; a designed part named after what it serves is never "not from the library". `pcad.propeller` lofts piecewise where one loft fails. Three
  catalogue parts: a 30.5 mm F405 flight controller, a 4-in-1 ESC, a 19 mm micro FPV camera.
- After the first look, a round streams each check's findings as the check lands (the fast checks first), then the
  verdict; `agent_build --view` shows the look and the findings on the page as they land, and the viewer's own builds
  show their first look before the review sheets.
- SolidCraft mode: `scdesign.Design.save` keeps SolidCraft's model cache. A headless save made while SolidCraft still
  checked an imported bought part left the cache out, so every open of the design (each round's `scraft.parts`, each
  MOTION pose's worker) evaluated the whole timeline again: the cycloidal actuator 65 s an open, 0.3 s with it. The
  save now waits for the check and saves again, as SolidCraft's own message asks.
- A build that ran cold is no longer run a second time, cold again, when one of its check workers dies (that retry is
  for a warm build only): the same answer at twice the time.
- The viewer exits after 20 minutes with no page open and no build (`STUDIO_VIEW_IDLE_MIN`, 0 = never): every agent
  round starts or reuses one, and they piled up. An unattended round (no terminal, or `PROMETHEUS_NO_VIEW=1`) opens no
  browser tab (`PROMETHEUS_OPEN_BROWSER=1` forces one); the verdict carries the viewer's address.
- The build guard counts the job's CPU seconds, not the wall clock (a busy machine slows a round, it does not make it
  a runaway), and grows with the design's parts and poses (a 190-part quadruped gets 2.4x): big full tiers on a busy
  4-core machine are no longer killed while they work.
- SolidCraft designs in the viewer: every version keeps the design it was built from (one copy per content,
  hard-linked); Restore / Undo put the design back, Diff says what changed in it in words, `studio_view wait` keys
  on the design as well as the program (no stale verdict right after a save).
- SolidCraft speed: a design whose geometry cache another SolidCraft version wrote is saved again once through the
  CLI in use and every later open takes that copy (the robot dog: 24 s -> 0.4 s per open, in every worker); bodies
  are cached by the content of their STEP export, so a save reloads only the bodies it changed.
- A bought part's placement check is keyed by its own export and probe, not the design's bytes: a save that left
  it alone does not check it again (robot dog: program 16 s -> 8 s after a save).
- The viewer starts a version's checks with its geometry, not after it (they read only the program), and its checks
  write no whole-model GLB / STL (it shows each part's own GLB; the robot dog's round 65 -> 39 s).
- The gallery's SolidCraft cycloidal and robot dog are saved again by their build scripts, so they carry their exact
  bought parts inside the .sc (the same parameters, features and bodies): on a fresh clone the cycloidal's bearings
  were SolidCraft's faceted export (checks 799 s, a worker out of memory) and both designs had findings their plain
  Prometheus versions do not. Both are clean now.
- GEAR_PAIRS meshes each part whole first, as before, and clips it to its partner only when that fails (the gripper's
  jaw): clipping every pair first made the cycloidal's motion check 19 -> 105 s and read a disc clipped round an
  output pin as overlapping it by 26 mm3.
- Save -> verdict on the gallery's SolidCraft designs: bottle 7 s, phone stand 8 s, cycloidal 38 s (was 152-297 s),
  robot dog 46 s (was 74 s).

## 0.1.0

The first public release of the CAD harness from the Prometheus project: the checks, the design loop, the browser
viewer with drawn feedback, path-traced renders, the parts catalogue, and 29 example designs.
