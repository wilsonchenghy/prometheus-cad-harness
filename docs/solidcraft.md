# SolidCraft as the CAD backend

[SolidCraft](https://solidcraft.io) is an open-source parametric CAD app (MIT / Apache-2.0) with an editable feature
timeline, a desktop app, a headless CLI and an MCP server. The harness can take a design's geometry from a SolidCraft
`.sc` file instead of build123d, so every check (motion, interference, requirements, strength, renders) runs on a
design you can also open and edit by hand in SolidCraft, with its history.

## Install

Download the app from [solidcraft.io/download](https://solidcraft.io/download) or the
[releases](https://github.com/tangency-labs/solidcraft/releases); `solidcraft-cli` comes with it (on macOS:
`SolidCraft.app/Contents/MacOS/solidcraft-cli`). The harness finds the CLI as `$SOLIDCRAFT_CLI`, then
`solidcraft-cli` on `PATH`.

## Use

```bash
export SOLIDCRAFT_CLI=/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli
python -m cad_bench.agent_build cad_bench/projects/solidcraft/phone_stand_sc.py out/      # a round on a .sc design
python -m cad_bench.sc_compare cad_bench/projects/phone_stand.py cad_bench/projects/solidcraft/phone_stand.sc
```

A program reads its parts and dimensions from the design, and keeps its declarations (the design lives beside the
program: the build gives the program its `__file__`, in the checked tiers as in the look tier):

```python
import os, scraft
SC_DESIGN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "NAME.sc")
V = scraft.values(SC_DESIGN, NOTCH=NOTCH)       # the design's parameters
parts = scraft.parts(SC_DESIGN, NOTCH=NOTCH)    # every body, posed by the same parameter
```

or builds it from a build script, as the skill's SolidCraft + Prometheus recipe does (`NAME_build.py` with a
`build(out_path)`, `NAME_sc.py` the harness program):

```python
import scdesign, scraft
SC_DESIGN = scdesign.build_script("handheld_build.py")   # handheld.sc, rebuilt by the round when the script changes
parts = scraft.parts(SC_DESIGN)
```

so a round is one command (`agent_build handheld_sc.py out/`), the build running in the round's warm worker.

Or it writes the design inline with `scdesign` (`box`, `cylinder`, `revolve`, `profile`, `fuse` / `cut`, `fillet`,
`safe_fillet` (pcad's rule: the radius the faces allow, edge by edge, the shortfall in the notes), `edge_break`, ...):
`scdesign.build_once(design)` returns the `.sc` path, which the build hands back to open in the app. `shape(name,
pcad_shape)` inserts a bought part once: the same geometry again, anywhere (a screw at every hole, a prop turned on
its motor), is a SolidCraft copy of the first body (milliseconds), not another STEP import, and comes back exact.

### The modelling helpers

Everything a plain Prometheus program draws with `pcad` is a `scdesign.Design` method (`occ_services/sclib.py`), with
pcad's arguments and pcad's frame (axis Z, standing on z = 0, centred in XY), so the two kinds of program agree part
for part (`tests/test_solidcraft_helpers.py` holds each against pcad by volume and bounding box). Where SolidCraft
has a feature for the thing, the helper is that feature, with history: the person edits its numbers in the app and
`scraft.parts(..., NAME=value)` follows a parameter. Where it has none, `pcad_part` inserts pcad's own body, exact.

| pcad | `Design` method | In SolidCraft |
|---|---|---|
| `rounded_profile`, `profile_extrude`, `rib` | `profile`, `rounded_rect`, `rib` | sketch (corners filleted) + extrude |
| `revolve_profile` | `revolve` | sketch + revolve |
| `rounded_box`, `hollow_box` | `rounded_box`, `hollow_box` | rounded sketch + extrude, rim Fillet, a cut |
| `enclosure` | `enclosure` | the two boxes, the lip, four `screw_boss`, four counterbore Holes |
| `screw_boss`, `heat_set_insert_hole` | `screw_boss`, `heat_set_pocket` | cylinder, Fillet, Hole |
| `snap_hook` | `snap_hook` | one XZ profile extruded both ways |
| `slot_cut`, `vent_slots` | `slot`, `vent_slots` | slot sketch + extrude (a Cut into the body, or a tool) |
| `hole_cut`, `counterbore_cut`, `countersink_cut` | `hole`, `counterbore`, `countersink` | Hole (simple / counterbore / countersink / tapped / clearance) |
| `text_emboss`, `text_engrave` | `text_emboss`, `text_engrave` | Text sketch + extrude join / cut (SolidCraft's font) |
| `spur_gear`, `helical_gear`, `ring_gear` | `spur_gear`, `helical_gear`, `ring_gear` | Gear (`gear.insert`: SolidCraft's involute), hub / bore / keyway as features |
| `rack` | `rack` | pcad's tooth outline as one profile |
| `worm` | `worm` | pcad's axial section as one revolve, D-bore cut |
| `pulley`, `sprocket`, `timing_pulley` | `pulley`, `sprocket`, `timing_pulley` | revolve / cylinders; one seat or groove patterned round and cut |
| `cycloid_disc` | `cycloid_disc` | pcad's outline as one profile, bore and pin holes cut |
| `hinge_knuckles` | `hinge_knuckles` | tubes along X (`a#0`, `a#1` ... one part), the pin |
| `d_shaft`, `d_bore_cut`, `hex_hub`, `spline_cut` | `d_shaft`, `d_bore`, `hex_hub`, `spline_cut` | cylinder + flat cut; polygon sketch + extrude |
| `threaded_rod`, `_shank(thread="modeled")` | `threaded_rod`, `thread` | Thread (SolidCraft's thread service, modelled or cosmetic) |
| `helical_ridge` (a sweep along `Helix`) | `helical_ridge` | Coil of a section |
| `compression_spring` | `compression_spring` | Coil of round wire |
| `tapered_link`, `rounded_plate` | `tapered_link`, `rounded_plate` | cylinders + tangent quad; rounded profile + rim Fillet |
| `Torus`, `Cone`, `RegularPolygon` | `torus`, `cone`, `polygon_prism` | primitives, polygon sketch |
| `PolarLocations`, `GridLocations` | `pattern_circular`, `pattern_rectangular` | patterns |
| `cable` | `cable` | Pipe along pcad's centre line (cables are usually routed in the `_sc.py` program) |
| `blend_union`, `blend_join` | `blend_join` | Combine + Fillet of the seam (pcad's fairing: `pcad_part`) |
| `edge_break`, `safe_fillet`, `safe_chamfer` | `edge_break`, `fillet`, `chamfer` | Fillet / Chamfer by edge points |
| `loft_sections`, `sweep`, `offset(openings)`, `mirror` | `loft`, `sweep`, `shell`, `mirror` | Loft, Sweep, Shell, Mirror |
| `spoked_ring`, `helmet_shell`, `curved_blades`, `fin_ray_finger`, `propeller`, `topopt_plate`, `zip_tie`, `ribbon`, every bought part | `pcad_part(name, fn, ...)`, `shape` | pcad's body inserted (STEP; BREP beside the design when STEP cannot carry it) |

Beyond pcad, SolidCraft's own plastic features are there too: `boss` (a drafted, ribbed post on a face) and
`snap_fit` (its cantilever with a catch); in the app, `pulley.insert` (GT2 / HTD with the real tooth) and
`shaft_spline.insert` (an involute or serration spline on a picked shaft or bore).

### Live or headless

`scraft.Session(connect=True)` drives the SolidCraft window: it starts the app with its control port (and the
design) if it is not open, so every edit shows as it happens and the person can edit alongside; a save re-checks in
the viewer. `scraft.Session(design=...)` runs headless: faster, nothing on screen.

### With the person: saves, history, undo

`python -m cad_bench.studio_view NAME_sc.py out/` (or `design.sc out/`) watches the design as it watches the
program: a save in SolidCraft rebuilds (the geometry first, the checks after) and the version's label says what
changed in the design (`scraft.describe_diff`: "parameter BASE_T: 12 mm -> 13 mm", a feature added or edited).
Every version keeps the design as it was built from (`out/versions/vNNNN/solidcraft/`, one copy per distinct content
under `out/designs/`, hard-linked), so the viewer's **History** tells versions of one program apart by the design:
**Diff** says what changed in the design in words under the code diff, **Restore** / **Undo** (`u`) put the design
back where the program reads it and rebuild once, and `studio_view wait out/` returns the verdict of the design as
it is now, never that of a version built from an earlier save.

### Speed: what a save costs

A `.sc` carries SolidCraft's computed geometry. Written by another SolidCraft version, that cache is stale and every
open recomputes the whole design (the gallery's robot dog: 24 s, in every process that opens it: the viewer's
worker, each MOTION pose's worker, the drawings, the agent's own edit session). The first slow open saves the
design again through the CLI in use under `~/.cache/prometheus/scraft/warm/` (keyed by the design's bytes and the
CLI; the same document, its bodies export byte for byte alike) and every later open takes that copy: 0.4 s.
`SCRAFT_WARM=0` turns it off. Bodies are cached by the content of their STEP export
(`~/.cache/prometheus/scraft/bodies/`), across saves and processes: an edit to one body leaves the others to come
back unread. A save of the robot dog's lid reaches the viewer's geometry in a few seconds, not 23.

### For an AI client (MCP)

SolidCraft's MCP server reads and writes only where it is allowed: give it the library and your work folder, or it
refuses to insert the parts and to save.

```bash
solidcraft-cli mcp --allow-path "$HOME/Library/Application Support/SolidCraft/generators" --allow-path "$PWD"
```

## Every output, from a SolidCraft design too

A SolidCraft-mode program is a harness program whose ``parts`` come from an ``.sc`` file, so everything plain
Prometheus makes of a design comes out of it by the same commands, from the same declarations. One command makes
them all and says which came out (``out/outputs.json``, a table on stdout; exit 0 when every output that applies
to the program came out):

```bash
python -m cad_bench.outputs cad_bench/projects/solidcraft/quadruped_sts_sc.py out/      # [--full] [--only a,b] [--skip c]
```

| Output | Command on its own | What a SolidCraft design gives |
|---|---|---|
| A round: STEP / STL / GLB of the model and every part, `render.png`, `views.png`, `views_color.png`, `closeups.png`, `exploded.png`, `schematic.png` (ELECTRICAL) | `python -m cad_bench.agent_build NAME_sc.py out/` | the same files, the same checks; the `.sc` is copied beside the build (`solidcraft` in the summary) |
| Drawing set: part sheets with sections and callouts, assembly sheets with balloons and a parts list, `drawings.pdf` | `python -m cad_bench.drawing_set NAME_sc.py out/drawings` | the same sheets: the bodies carry the design's names, the program's MATERIALS and ASSEMBLY |
| Fab pack: `print/*.stl`, `cut/*.dxf`, `make/*.step`, `assembly.step.xz`, `bom.csv` | `python -m cad_bench.fab_pack NAME_sc.py out/fab` | the same pack |
| Studio still, turntable, exploded view (Mitsuba) | `python -m cad_bench.pbr_render NAME_sc.py out.png [--orbit 48] [--explode 1]` | the same renders: `--set ABAD=15` poses the design through its parameter, as it poses a build123d program |
| Assembly animation from ASSEMBLY | `python -m occ_services.assembly_anim NAME_sc.py out.gif` | the same |
| Motion animation from MOTION | `python -m cad_bench.motion_anim NAME_sc.py out.gif` | the same; every frame is a pose of the design through the open session (0.3 s a pose) |
| MuJoCo model from JOINTS, loaded and stepped | `python -m cad_bench.export_mjcf NAME_sc.py out/mjcf --check` | the same body tree, masses and actuators |
| URDF from JOINTS (ROS, Isaac, PyBullet, Drake; MuJoCo reads it too), loaded and stepped | `python -m cad_bench.export_urdf NAME_sc.py out/urdf --check` | the same |

The URDF export (`cad_bench/export_urdf.py`) is the MJCF export's companion: the JOINTS tree as links, every
link's frame at its joint's axis point, limits from the ranges, effort and velocity from ACTUATORS, inertia from the
harness's masses, one visual and one collision mesh per part (cables visual only), a `<mujoco>` extension so MuJoCo
loads it as written.

Checked on the gallery's four SolidCraft designs (phone stand, glass bottle, cycloidal actuator, robot dog): every
output that applies came out of each, the same as from the build123d programs. What stood in the way, now fixed:

- **The review renders without numba.** The drawing's hole test fell back to trimesh's `contains()`: on the robot
  dog (487k triangles) a round's renders took 9 minutes and 8 GB, and a 16 GB machine killed the round, plain or
  SolidCraft alike. The fallback is now a numpy ray parity (half a second, 0.5 GB); with numba (in
  `requirements.txt`) the renders take 25 s.
- **Bought parts read every process.** Each bought part's STEP inside the `.sc` was parsed in every new process
  (5.4 s for the robot dog, every round's worker); it is now kept as BREP under the cache by its content.
- **A new pose's parameter values.** `scraft.values(...)` opened a fresh CLI at every new pose (5 s) while
  `scraft.parts` posed the open session in 0.2 s; both now share the process's session.

Warm quick rounds after these (the second round of the same design), on a 4-core Linux container:

| Design | Plain Prometheus | SolidCraft + Prometheus |
|---|---|---|
| phone stand | 8 s | 10 s |
| robot dog (68 parts) | 33 s | 34 s |

## The pieces

| File | What it does |
|---|---|
| `occ_services/scraft.py` | The bridge: bodies as harness parts, parameters, a live `Session` with the open app (`connect="127.0.0.1:7878"`), diffs between saves |
| `occ_services/scdesign.py` | Writing SolidCraft designs from Python |
| `cad_bench/outputs.py` | Every output of a design in one command, with a table of what came out |
| `cad_bench/export_urdf.py` | URDF from JOINTS (the MJCF export's companion) |
| `cad_bench/sc_compare.py` | A harness program against a SolidCraft design, part by part |
| `cad_bench/sc_kernel_bench.py` | OCCT against SolidCraft's kernel on the harness's own parts |
| `cad_bench/sc_app.py` | The desktop app on a machine with no screen (a cloud container) |
| `cad_bench/projects/solidcraft/` | SolidCraft versions of gallery designs (`*_sc.py` + `.sc`): the phone stand, glass bottle, cycloidal actuator and robot dog |

Generated part caches (`*.sc.parts/*.brep`) are rebuilt on first use and are not committed: a bought part OCCT cannot read back from STEP (a ball bearing) travels inside the `.sc` itself (`prometheus/parts/`, written by `scdesign.save`; SolidCraft leaves the entries alone), and a placed part's own-frame shape is derived from its recorded placement.

## The harness's parts in the app

`python -m cad_bench.sc_library build` packages the harness's bought-part catalogue (servos, motors, bearings,
heat-set inserts, rod ends, linear-guide carriages and rails, NEMA 17 steppers, GL30 gimbal motors, the QDD actuators (`AK70-10`, `RMD-X8`, ...: [docs/actuators.md](actuators.md)), RC wheels, GT2 pulleys, propellers, 2020 extrusions, every catalogue board, and socket / button head screws, hex bolts, nuts and washers M2-M8 (`SHCS-M3X10`, `BHCS-M3X8`, `NUT-M3`, `WASHER-M3`), 258 parts) as SolidCraft part
packages in its generators folder, each in its real colours. In the app, insert one by its code (`SG90`, `RPI5`,
`BEARING-608`); an agent calls `generator.insert {generator: "prometheus-sg90"}`. Screws, nuts, washers and pins
are SolidCraft's own (`parts.insert`).
