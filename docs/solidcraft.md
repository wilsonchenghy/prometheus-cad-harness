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
`edge_break`, ...): `scdesign.build_once(design)` returns the `.sc` path, which the build hands back to open in the app.

### Live or headless

`scraft.Session(connect=True)` drives the SolidCraft window: it starts the app with its control port (and the
design) if it is not open, so every edit shows as it happens and the person can edit alongside; a save re-checks in
the viewer. `scraft.Session(design=...)` runs headless: faster, nothing on screen.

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
