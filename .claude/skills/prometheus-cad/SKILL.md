---
name: prometheus-cad
description: Design mechanical products and robots in code with the Prometheus CAD harness - a build123d program built and checked for collisions, motion, actuator torque, strength (FEA), bolts, printability / CNC, electronics and looks, shown in the browser where the person draws feedback on the model. Use for any CAD design, mechanism, robot, enclosure, product or 3D-printable part.
---

# Prometheus CAD

The harness lives in {{REPO}} (a clone of github.com/wilsonchenghy/prometheus-cad-harness). Run everything from there
with its venv: `cd {{REPO}} && source .venv/bin/activate`.

Read `AGENTS.md` first (working with the person, the rules), then follow `occ_services/agent_instructions.md` (the
design loop) step by step. `occ_services/ai_prompts_v2.py` documents every declaration a program can make.

## A round

`python -m cad_bench.agent_build prog.py out/ --log=out/rounds.json 2>/dev/null | head -60` (quick tier; `--look` for
the look in seconds; `--full` before calling it done). Its first line is `look: out/look.png`, the parts as built,
seconds in: open it at once. Each check's findings follow as they land, then the verdict JSON. Fix every blocking
item, or explain in `CHECKS` why it does not apply.

Run every round in the foreground and wait for it: a big assembly's round takes 10-20 min, so give the command a long
timeout. Never end your turn while a round runs in the background: run unattended, that ends the whole run with the
design unchecked. Look at `look.png` (`--look`, a minute) every few rounds and fix what an engineer would see first:
plain boxes, raw edges, bought parts missing or hidden.

## With the person watching

1. `python -m cad_bench.studio_view prog.py out/` opens the viewer, which rebuilds on every save. Open it in their
   browser.
2. `python -m cad_bench.studio_view next out/ --wait 540` returns their next note: the text, the marked parts and
   `images.marked`. Look at the image.
3. Edit the program, then `python -m cad_bench.studio_view wait out/` for the verdict.
4. `python -m cad_bench.studio_view done out/ fb_NNNN "what you changed"` closes the note.
5. `python -m cad_bench.studio_view say out/ "text" --parts a,b` tells them something beside the parts.

## Inside SolidCraft (SolidCraft + Prometheus mode, its AI panel, or any `.sc` design)

The same design loop and the same quality bar as plain Prometheus (`AGENTS.md`, `occ_services/agent_instructions.md`:
requirements, CHOICES, rounds, looks, full tier clean). Only where the geometry lives changes. Two files, as the
gallery's SolidCraft designs (`cad_bench/projects/solidcraft/phone_stand_build.py` + `phone_stand_sc.py`: read them
for the idiom, never copy their numbers):

1. `NAME_build.py` writes `NAME.sc` with `scdesign.Design` (`occ_services/scdesign.py`; `Design(connect=True)` builds
   in the app in front of the person, opening it if closed; plain `Design()` is headless and faster):
   - designed parts as SolidCraft features with history: `profile` / `revolve` / `loft` / `sweep`, `fuse` / `cut`,
     `fillet` / `safe_fillet`, `edge_break` (the harness's rule), `shell`, `mirror`, `pattern_circular`; the sizes that matter as
     `param`s so the person can edit them in the app (and so an edit to one is set on the built design in seconds,
     where an edit to a feature re-runs the script from that feature on);
   - every pcad helper as a `Design` method with pcad's arguments (`docs/solidcraft.md`, "The modelling
     helpers"): `spur_gear` / `ring_gear` / `rack` / `worm`, `pulley` / `timing_pulley` / `sprocket`, `cycloid_disc`,
     `enclosure` / `screw_boss` / `snap_hook` / `vent_slots`, `hole` / `counterbore` / `countersink` / `thread`,
     `text_emboss` / `text_engrave`, `d_shaft` / `hex_hub` / `spline_cut`, `hinge_knuckles`, `compression_spring`,
     `tapered_link` / `rounded_plate`, `cable`, `blend_join`: SolidCraft features with history, their numbers editable
     in the app;
   - what SolidCraft has no feature for (`spoked_ring`, `helmet_shell`, freeform blends, `boards.board(...)`) and
     every bought part (pcad / catalogue: motors, bearings, screws, boards) as a body with `d.pcad_part(name, fn,
     ...)` / `d.shape(name, shape)`: the same models, sizes and colours as plain Prometheus;
   - joints as parameters (`ABAD`, `HIP`, `KNEE` deg) driving `move` features, child first, about each joint's axis,
     and these pose moves LAST in the timeline, after every bought part and finished body: a parameter change
     recomputes every feature from the first it touches, so each MOTION pose costs the moves alone, not the design.
   - rounding that SolidCraft's kernel takes: a pcad piece you
     join into a designed part comes in already rounded, `d.shape(name, piece, probe=False, edge_break=1.0)`; break
     each designed piece's edges on its own before you join it (`d.edge_break(beam, 1.0)`, then `d.fuse(...)`), so the
     joined part's `edge_break` has only the seams left; prefer flat-faced features (a side outline extruded with
     `profile(..., plane=...)`) to two-section lofts where the shape allows: SolidCraft rounds flat faces at once and
     refuses many edges on lofted ones. The build's notes list every edge left sharp.
2. `NAME_sc.py` is a normal harness program: `SC_DESIGN = scdesign.from_script(".../NAME_build.py")` (the round
   rebuilds NAME.sc itself whenever the build script changed, on its warm server, only the steps after the edit: one
   command per iteration, never a stale design; `scdesign.build_script` is the plain rebuild),
   `parts = scraft.parts(SC_DESIGN, **pose)`, dimensions from `scraft.values(SC_DESIGN)`, and every declaration
   (MOTION, ACTUATORS, REQUIRE, CHOICES, ASSEMBLY, COLORS ...); cables are routed here from the pose. Rounds:
   `agent_build NAME_sc.py out/`: edit the build script, run the round; `out/look.png` shows the geometry seconds
   in, before the checks finish. A size that is a `param` can also be tried without a rebuild:
   `scraft.parts(SC_DESIGN, RF="12 mm")` recomputes the design with it in seconds.
   Styled shells: a rounded plan (`profile`) with its faces' edges filleted is exact in both kernels; hollow it with
   the same form inset by the wall and split it with `intersect` against a box (the handheld,
   `cad_bench/benchmarks/sc_parity/handheld/`).

Never hand-write SolidCraft command lists for a whole design (a raw `generator.insert` / `solid.box` batch): that is
what made plain boxes. The harness is the only judge: done is the full tier clean, never SolidCraft's own checks or
its assistant. A bought part drawn as a box or cylinder, or SolidCraft's own `parts.insert`, blocks the build ("Not
from the parts library"). In the app by hand, the same parts are SolidCraft parts by code (`SG90`, `SHCS-M3X10`;
`python -m cad_bench.sc_library list`). Every deliverable a plain design gets (drawing set, fab pack, STEP /
STL / GLB, studio still and turntable, exploded view, assembly and motion animations, MJCF and URDF) comes
out of the `_sc.py` program by the same commands: `python -m cad_bench.outputs NAME_sc.py out/` makes them all
and lists which came out. Every check runs on a `.sc` design as on a build123d program (`cad_bench/sc_checks.py`
proves it). `docs/solidcraft.md` has both matrices.

## Rules

- Requirements before parts: ask how they make parts, who it is for, the budget. Write `CHOICES` with the part you
  passed over.
- Start every design from a blank file. Read the examples in `cad_bench/projects/` for the idiom, never copy their
  numbers.
- Real bought parts only: `board()` catalogue parts or the maker's drawing, never a bare box.
- The first glance: break every outside edge (`pcad.edge_break`), one body colour, one dark, one sparing accent, one
  or two screw sizes.
