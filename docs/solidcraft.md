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

## Every check on a SolidCraft design

Every check in `occ_services/check_plan.py` runs on a `.sc` design exactly as on a build123d program: the parts come
from `scraft.parts`, the declarations from the program, and the checks never ask which kernel made a solid. The proof is
`cad_bench/sc_checks.py`: nine small designs, each written once as a `design(d)` function and built twice, as a
SolidCraft design (`scdesign.Design`: features, parameters, bought parts by `d.shape`) and as its build123d twin (the
same calls on build123d / pcad), with the same declarations and a deliberate fault per check. A check passes when it
raises the same items on the `.sc` build as on the twin (the same findings; a number may differ by a hair where the two
kernels mesh a part differently). `tests/test_solidcraft_checks.py` holds every check to this, and runs the drawings,
the renders, the `--look` tier and the viewer's build on a `.sc` design.

```bash
python -m cad_bench.sc_checks run out.json          # build every design both ways (the full tier), print the matrix
python -m cad_bench.sc_checks show out.json         # the matrix again
python -m cad_bench.sc_checks write arm out/        # one design's program, to build by hand (--b3d for the twin)
```

Each design's full-tier round on the `.sc` side ran in: arm 3.1 s, bracket 16.2 s, enclosure 7.6 s, looks 2.7 s, walker 6.1 s, finger 2.8 s, cube 3.7 s, rocket 2.4 s, limits 4.5 s (SolidCraft 0.55, 4 cores). The MOTION poses of a
`.sc` design cost one CLI export each (the walker: 6 s against 3 s for its twin); the rest is the harness.

The gallery ports against their build123d twins (`python -m cad_bench.check_matrix twins`, quick tier, a fresh clone, cold caches):

| port | judged as its twin | round, .sc / build123d |
|---|---|---|
| `phone_stand_sc` | same (0 blocking) | 39 s / 7 s |
| `glass_bottle_sc` | same (0 blocking) | 15 s / 4 s |
| `cycloidal_actuator_sc` | same (0 blocking) | 114 s / 131 s |
| `robot_dog_sc` | same (0 blocking) | 180 s / 115 s |

| check | what | design | on the .sc build | same items as the twin |
|---|---|---|---|---|
| `spec` | SPEC sizes / counts met | arm | ran, 1 item(s) | yes |
| `solids` | one valid solid per part | arm | ran, clean | yes |
| `solids` | one valid solid per part | looks | ran, 1 item(s) | yes |
| `mesh` | every part meshes closed | arm | ran, clean | yes |
| `size_limit` | model within the part limit of the assembly checks | limits | ran, 1 item(s) | yes |
| `harness` | no check crashed | limits | ran, 1 item(s) | yes |
| `interference` | no two parts in the same space | arm | ran, 1 item(s) | yes |
| `floating` | every part touches the assembly | arm | ran, clean | yes |
| `floating` | every part touches the assembly | looks | ran, 1 item(s) | yes |
| `motion` | MOTION poses: collisions, near misses, gears, linkages | arm | ran, 3 item(s) | yes |
| `motion` | MOTION poses: collisions, near misses, gears, linkages | walker | ran, 4 item(s) | yes |
| `joints` | JOINTS swept over their range | arm | ran, 1 item(s) | yes |
| `motion_load` | MOTION holds against gravity / springs | arm | ran, 1 item(s) | yes |
| `joint_torque` | joint torque against TORQUE_LIMIT | arm | ran, 1 item(s) | yes |
| `joint_torque` | joint torque against TORQUE_LIMIT | walker | ran, clean | yes |
| `actuators` | actuator torque / speed margins | arm | ran, 1 item(s) | yes |
| `play` | free-play budget per output | arm | ran, 1 item(s) | yes |
| `require` | REQUIRE on OUTPUTS | arm | ran, 1 item(s) | yes |
| `tendons` | tendon loops, sheaths, tensions | finger | ran, 5 item(s) | yes |
| `drive` | DRIVE torque paths | arm | ran, 1 item(s) | yes |
| `wheels` | wheels, tyres, traction | walker | ran, 3 item(s) | yes |
| `ball_joints` | ball joints seated | walker | ran, 1 item(s) | yes |
| `stance` | standing joint torques, CG over the feet | walker | ran, 3 item(s) | yes |
| `support` | CG margin inside the supports | walker | ran, 1 item(s) | yes |
| `balance` | balance (reaction-wheel or two-wheeled) | cube | ran, 1 item(s) | yes |
| `rocket` | stability, thrust, gimbal authority | rocket | ran, 1 item(s) | yes |
| `fastening` | every part is held by something | arm | ran, 1 item(s) | yes |
| `fastening` | every part is held by something | bracket | ran, clean | yes |
| `bolts` | bolted joints: tension / shear | bracket | ran, 2 item(s) | yes |
| `screw_access` | a driver reaches every screw | bracket | ran, 1 item(s) | yes |
| `assembly_seq` | built in small steps, not big glue-ups | bracket | ran, clean | yes |
| `assembly_stuck` | every part can be put in by a straight move | bracket | ran, clean | yes |
| `structure` | FEA per load case | bracket | ran, 3 item(s) | yes |
| `joint_loads` | bearing loads against their ratings | arm | ran, 2 item(s) | yes |
| `electrical` | circuit ratings, budget, wire routes | enclosure | ran, 3 item(s) | yes |
| `pcbs` | own boards: nets, copper, clearances | enclosure | ran, 3 item(s) | yes |
| `boards` | catalogue boards: ports, mounting, removal | enclosure | ran, 1 item(s) | yes |
| `thermal` | heat against the vents | enclosure | ran, 2 item(s) | yes |
| `connectors` | plug and cable-bend room | enclosure | ran, 1 item(s) | yes |
| `bed_fit` | printed parts fit the bed | bracket | ran, 1 item(s) | yes |
| `cnc` | machined parts: setups, corners | bracket | ran, 2 item(s) | yes |
| `process` | metal parts say how they are made | bracket | ran, 1 item(s) | yes |
| `choices` | system requirements set the actuators / power (CHOICES) | arm | ran, 1 item(s) | yes |
| `rounding` | fillets came out as asked | bracket | ran, clean | yes |
| `feature_audit` | every hole / cut has a job | bracket | ran, 1 item(s) | yes |
| `stacked_faces` | no plates a hairline apart | looks | ran, 1 item(s) | yes |
| `pass_through` | no bought part poking through a designed one | looks | ran, 1 item(s) | yes |
| `edge_breaks` | outside edges broken (no raw saw-cut parts) | enclosure | ran, 4 item(s) | yes |
| `edge_breaks` | outside edges broken (no raw saw-cut parts) | looks | ran, 4 item(s) | yes |
| `off_library` | SolidCraft designs use the harness's bought parts | looks | ran, 1 item(s) | SolidCraft only: it fired on the .sc build, the twin has no design file |
| `stand_ins` | bought parts modelled, not bare boxes | looks | ran, 1 item(s) | yes |
| `ledges` | no near-flush steps on the outer skin | looks | ran, 1 item(s) | yes |
| `seams` | no seam lines where a union left one surface split | looks | ran, clean | yes |
| `radius_families` | one radius family per part, not many unrelated radii | looks | ran, 1 item(s) | yes |
| `near_coaxial` | holes, bores and pins meant to share an axis share it | looks | ran, 1 item(s) | yes |

Notes:
- `rocket`: `occ_services/rocket_check.py` imports `cad_bench.rocket`, which this repository does not have; the check
  fails with the same message on both backends. The row proves the path, not the check.
- `seams`: `scraft` merges the faces SolidCraft's STEP writer splits along one surface (`_unify`), so a `.sc` design has
  no seam lines a build123d one would not have; the check ran clean on both.
- `rounding`: an `edge_break` SolidCraft could not finish is written as `notes.json` beside and inside the design
  by `scdesign.Design.save`, and the build reads it into `fillet_report` (`scraft.fillet_rows`), as it reads pcad's
  `FILLET_LOG` for a build123d program: what stayed sharp is a looks item, never a blocking failure, on both.
- A body the bridge had to load from SolidCraft's tessellation (its STEP read back unsound: planar faces only, so the
  hole-reading checks see no holes on it) is listed in the build's `solidcraft` row as `mesh_loaded`. A bought part
  OCCT cannot read back from STEP (a ball bearing) travels inside the `.sc` (`prometheus/parts/`); a design saved
  before that gets its parts with `scraft.carry_exact` (done for the cycloidal actuator's four bearings: in a clone
  they came back invalid, or from the mesh in an 877 s round; now exact, 114 s cold and 55 s warm). A placed board
  (`Pos(...) * board(...)`) gets its own-frame shape derived solid by solid, so the board checks read its placement
  as for a build123d program (the dog's battery had read as moved after `board()`). The edge-break notes travel in
  the design too.
- `off_library` exists for SolidCraft designs alone (a servo drawn as a box in the app): no twin.

Every declaration `occ_services/ai_prompts_v2.py` documents, the check or tool that reads it, and the design here (or
the gallery port) that makes it:

| declaration | read by | made by |
|---|---|---|
| `SPEC` | spec | arm, phone_stand_sc, glass_bottle_sc |
| `MOTION` | motion (poses as SolidCraft parameters) | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc, hinged_box_inline |
| `JOINTS` | joints, joint_torque, joint_loads | arm, quadruped_sts_sc, cycloidal_actuator_sc, hinged_box_inline |
| `TORQUE_LIMIT` | joint_torque, stance | arm, quadruped_sts_sc |
| `ACTUATORS` | actuators (+ ACTUATOR_TORQUE, the older form) | arm, quadruped_sts_sc |
| `ACTUATOR_TORQUE` | motion_load (older form of ACTUATORS) | cycloidal_actuator_sc |
| `PLAY` | play | arm |
| `REQUIRE` | require | arm, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `OUTPUTS` | require, actuators | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `OUTPUT_UNITS` | motion_load (a rotary output) | arm, cycloidal_actuator_sc |
| `LOADS` | motion_load, joint_torque, joint_loads (springs, friction, external, gravity) | arm |
| `SNAP_PAIRS` | motion (a snap's deflection is not a collision) | arm |
| `GEAR_PAIRS` | motion (gear meshes), drive | walker, cycloidal_actuator_sc |
| `DRIVE` | drive | arm, quadruped_sts_sc, cycloidal_actuator_sc |
| `TRACTION` | wheels | walker |
| `ROLES` | wheels | walker |
| `STANCE` | stance, actuators (stance_joint) | walker, quadruped_sts_sc |
| `SUPPORT` | support (and every MOTION pose) | walker, quadruped_sts_sc, phone_stand_sc |
| `BALANCE` | balance | cube |
| `ROCKET` | rocket | rocket |
| `TENDONS` | tendons | finger |
| `BOLTS` | bolts | bracket |
| `STRUCTURE` | structure | bracket, quadruped_sts_sc |
| `ELECTRICAL` | electrical, choices | enclosure, quadruped_sts_sc |
| `PCBS` | pcbs | enclosure |
| `BOARDS` | boards, thermal | enclosure, quadruped_sts_sc |
| `THERMAL` | thermal | enclosure, quadruped_sts_sc |
| `CONNECTORS` | connectors | enclosure, phone_stand_sc |
| `PASS_THROUGH` | pass_through | quadruped_sts_sc |
| `HIDDEN_OK` | edge_breaks (see-through) | enclosure |
| `FEATURE_PURPOSE` | feature_audit | bracket, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `ASSEMBLY` | screw_access, assembly_seq, the animation | bracket, quadruped_sts_sc, phone_stand_sc |
| `JOINS` | fastening, motion (integrity), ball_joints, drive | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `ROOT` | fastening | arm, phone_stand_sc, cycloidal_actuator_sc |
| `PURCHASED` | every check's bought parts | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `PLACEHOLDER` | the summary's placeholders, stand_ins | walker |
| `IMPORTED` | imported_notes | arm |
| `MIRRORED` | interference, motion (mirrored copies skipped) | walker |
| `FLEX` | joints (left out of the rigid sweep), motion | arm, quadruped_sts_sc, phone_stand_sc, cycloidal_actuator_sc |
| `MASSES` | mass: stance, support, joint_torque, balance, rocket | arm, quadruped_sts_sc, phone_stand_sc |
| `DENSITY` | mass | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `MATERIALS` | wheels, process, drawings | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc |
| `PROCESS` | cnc, bed_fit, process, looks | bracket, cycloidal_actuator_sc |
| `PRINT_BED` | bed_fit | bracket |
| `CNC_MIN_CORNER_R` | cnc | bracket |
| `CHOICES` | choices | walker, quadruped_sts_sc, cycloidal_actuator_sc |
| `INTENT` | the check plan | looks |
| `CHECKS` | the check plan | looks |
| `IMPROVE` | the summary's improve list | walker |
| `REFERENCES` | the summary's references | walker |
| `COLORS` | renders, the viewer, the painted .sc | arm, quadruped_sts_sc, phone_stand_sc, glass_bottle_sc, cycloidal_actuator_sc, hinged_box_inline |
| `FINISHES` | the viewer's Adjust tab | looks |
| `DRAWING_NOTES` | the drawing set | bracket, cycloidal_actuator_sc |
| `BOM` | fab_pack | bracket |
| `EXPLODE` | the exploded view | (a viewer / tool input: the same code on both backends) |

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
