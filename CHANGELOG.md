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

## 0.1.0

The first public release of the CAD harness from the Prometheus project: the checks, the design loop, the browser
viewer with drawn feedback, path-traced renders, the parts catalogue, and 29 example designs.
