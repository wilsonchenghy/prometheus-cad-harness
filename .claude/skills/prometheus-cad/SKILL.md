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
the look in seconds; `--full` before calling it done). Fix every blocking item, or explain in `CHECKS` why it does not
apply.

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

## Inside SolidCraft (its AI panel, or any `.sc` design)

Edit the design with SolidCraft's own tools and save; check it with the harness:
`SOLIDCRAFT_CLI=<SolidCraft.app>/Contents/MacOS/solidcraft-cli python -m cad_bench.agent_build design.sc out/` (`--full`
before calling it done; `studio_view design.sc out/` re-checks on every save). Bought parts come from the harness's
library, installed as SolidCraft parts by `python -m cad_bench.sc_library build`: insert them by code (`SG90` with `SG90-HORN` as its own part so it turns,
`NEMA17-40`, `BEARING-608`, `SHCS-M3X10`, `NUT-M3`; `sc_library list` names them all). `docs/solidcraft.md`.

Live (the person watching in the app) or headless (faster, nothing on screen), from Python:

```python
import sys; sys.path.insert(0, "occ_services"); import scraft
with scraft.Session(connect=True, design="out/design.sc") as s:   # live: opens SolidCraft if it is closed
# with scraft.Session(design="out/design.sc") as s:               # headless
    s.call("call_command", id="generator.insert", params={"generator": "prometheus-sg90", "code": "SG90"})
    s.batch([{"command": "solid.box", "params": {"length": 40, "width": 30, "height": 4}}])
    s.save("out/design.sc")
```

In this mode the harness is the only judge and the only parts source. Never call a design done on SolidCraft's own
checks (`inspect_design`, `measure`) or its assistant: done is `agent_build design.sc out/ --full` with no blocking
items. Never use SolidCraft's own parts (`parts.insert`) or a drawn box / cylinder for a bought part: the build blocks
on any ("Not from the parts library").

## Rules

- Requirements before parts: ask how they make parts, who it is for, the budget. Write `CHOICES` with the part you
  passed over.
- Start every design from a blank file. Read the examples in `cad_bench/projects/` for the idiom, never copy their
  numbers.
- Real bought parts only: `board()` catalogue parts or the maker's drawing, never a bare box.
- The first glance: break every outside edge (`pcad.edge_break`), one body colour, one dark, one sparing accent, one
  or two screw sizes.
