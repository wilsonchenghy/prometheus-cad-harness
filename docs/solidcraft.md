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

or writes the design inline with `scdesign` (`box`, `cylinder`, `revolve`, `profile`, `fuse` / `cut`, `fillet`,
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

### Iteration speed: warm servers, the build journal, the first look

Every design has a warm server: `solidcraft-cli mcp --headless --http` with that design open, started on demand
(`scraft.daemon`) and shared by every harness process (the build script's next run, each MOTION pose's worker, the
viewer's next round). Nothing reopens or recomputes the design: a pose is one batch (its parameters set, every
body exported). It stops after `SCRAFT_DAEMON_IDLE_S` (default 1800 s) without a request, with
`python -m occ_services.warm_runner stop`, or with `SCRAFT_DAEMON=0` nothing is started.

A build script (`NAME_build.py`) builds on the design's server with a journal of every command and reply. The next
build of the same design replays the journal up to the first step that differs from the last build, undoes the
engine back to that point, and runs only the rest for real: a one-dimension edit costs the steps after it, not the
design. The harness program takes the design from the script, so one round rebuilds and checks:

```python
SC_DESIGN = scdesign.from_script(os.path.join(HERE, "phone_stand_build.py"))   # built when the script changed
parts = scraft.parts(SC_DESIGN, NOTCH=NOTCH)
```

Bodies a rebuild left as they were load from a cache by content (`~/.cache/prometheus/scraft/bodies`), so only the
changed body is read from STEP and checked again. A round's `out/look.png` is written as soon as the geometry is
built, before the checks finish: look at it while the round runs (`timings.look` says when it was ready).

### For an AI client (MCP)

SolidCraft's MCP server reads and writes only where it is allowed: give it the library and your work folder, or it
refuses to insert the parts and to save.

```bash
solidcraft-cli mcp --allow-path "$HOME/Library/Application Support/SolidCraft/generators" --allow-path "$PWD"
```

## The pieces

| File | What it does |
|---|---|
| `occ_services/scraft.py` | The bridge: bodies as harness parts, parameters, a live `Session` with the open app (`connect="127.0.0.1:7878"`), diffs between saves |
| `occ_services/scdesign.py` | Writing SolidCraft designs from Python |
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
