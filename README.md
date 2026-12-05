<img src="media/prometheus-icon.png" width="72" alt="Prometheus">

# Prometheus CAD

An AI agent that helps you design real mechanical products in code: robots, mechanisms, enclosures, consumer
products.

The agent writes a [build123d](https://github.com/gumyr/build123d) program. The harness builds it and checks it the
way an engineer would. It finds:
- parts that collide or float;
- joints that bind across their range;
- motors too weak for the load, and frames that bend (FEA);
- bolts that don't reach, and parts you can't print or machine;
- a design that looks amateur.

You watch every version in your browser and draw your feedback straight on the model.

![Designs made with the harness](media/gallery.jpg)

## Install

Open [Claude Code](https://claude.com/claude-code) and type:

> Install https://github.com/wilsonchenghy/prometheus-cad-harness

Without an agent: `curl -fsSL https://raw.githubusercontent.com/wilsonchenghy/prometheus-cad-harness/main/install.sh | bash`

<sub>For the agent: run the install script above, then `python -m cad_bench.doctor` in the clone's `.venv`. It names
anything missing and how to add it. Ask before installing system software.</sub>

## Use

Tell the agent what you want to make, in your own words:

> Design a desk lamp with a weighted base and an arm that folds flat.

> A two-wheeled balancing robot with BLDC motors, an ESP32 and a 3S pack.

> Make the kickstand feet rounder and check it still holds a phone at 70 degrees.

It asks for your requirements first, then shows each version in your browser:
- every part, how it is made, and every check result;
- drawings, a bill of materials, path-traced renders, STEP files, and a MuJoCo model for simulation.

Circle a spot on the model and type a change; the agent makes it and the page rebuilds.

Open the gallery of examples: `python -m cad_bench.studio_view` (each card opens in the viewer).

## More

- [Getting started](docs/getting-started.md): from a clean checkout to a design in the viewer, in 10 commands
- [AGENTS.md](AGENTS.md): how an agent works with you
- [The design loop](occ_services/agent_instructions.md): the steps the agent follows, round by round
- [Declarations](occ_services/ai_prompts_v2.py): everything a program can declare (joints, motion, loads, bolts,
  requirements)
- [QDD actuators](docs/actuators.md): the off-the-shelf robot actuators in the catalogue (CubeMars AK, Unitree GO,
  MyActuator RMD, Steadywin GIM), with their ratings and sources, to design a leg or an arm around
- [SolidCraft](docs/solidcraft.md): build and check designs you can also open and edit in the SolidCraft CAD app
- PCBs inside your designs: [prometheus-pcb-harness](https://github.com/wilsonchenghy/prometheus-pcb-harness)

Apache-2.0. Catalogue part models are downloaded on first use from their makers and the FreeCAD and KiCad libraries,
under their own licences. The one model in this repository, the Feetech STS3215 servo, is Apache-2.0
(`occ_services/vendor/LICENSE-SO-ARM100`).
