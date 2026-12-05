# SolidCraft parity: a Raspberry Pi 5 handheld

The same brief designed twice from a blank file: (1) plain Prometheus (`plain/handheld.py`, build123d) and (2)
SolidCraft + Prometheus mode as the skill's "Inside SolidCraft" section says (`solidcraft/handheld_build.py` writes
`handheld.sc` with scdesign features and parameters; `solidcraft/handheld_sc.py` is the harness program on it).

Brief: a handheld enclosure for a Raspberry Pi 5 with a 2.8 inch touch display, a 2S 18650 pack, USB-C charging and a
power switch; a rounded consumer-product shell in two printed halves held by M3 screws into heat-set inserts, vents
over the SoC, comfortable in two hands. Requirements written for an unattended run: FDM printer, PETG; personal
indoor use; bought parts beyond the Pi and display under ~10 USD; at least 4 h on a charge; under 600 g.

Both: 172 x 112 x 36 mm, the PiTFT Plus 2.8 capacitive on a tall header over the Pi 5 with its Active Cooler, two
18650 in Keystone holders in the grips, a Pololu D36V28F5 buck, a 2S USB-C charger module, a KCD1 rocker in the
back, six M3 x 20 into heat-set inserts, a 1.2 mm lip, vents in the back, the front and both long edges, every wire
routed in its own lane.

| | plain Prometheus | SolidCraft + Prometheus |
|---|---|---|
| fit (1-10) | 8 | 8 |
| works | 7 | 7 |
| professional look | 6 | 6 |
| makeable | 8 | 8 |
| full tier | clean (9 rounds) | clean (first round) |
| one edit, quick tier with renders | 40 s, first look at 11 s | 58 s, first look at 28 s (the design's rebuild: 17 s) |
| one edit, no renders | 24 s | 40 s |
| look tier alone | 7 s | 3 s |

Times on a 4-core cloud container, warm caches, after a face-radius edit (R11 to R12). SolidCraft mode is slower by
its build: SolidCraft's own booleans and fillets (~7 s) and one RPC per feature. The first round after a harness
update is minutes in both modes (the bought parts' vendor models meshed again).

What it took in the harness: the PiTFT Plus 2.8, the Pololu D36V28F5, the KCD1 rocker (drawn, not boxes) and a 2S
USB-C charger in the catalogue (both modes); `scdesign.build_script`, so a SolidCraft round rebuilds its own design
when the build script changes (one command per iteration, as in plain Prometheus, never a stale `.sc`; before, a
separate build process each iteration, +5 s); bought-part inserts check each geometry's STEP read-back once and
write the probe once (-1.5 s a build).

Run: `python -m cad_bench.agent_build cad_bench/benchmarks/sc_parity/handheld/solidcraft/handheld_sc.py out/` (and the
same for `plain/handheld.py`). Weakest points: each program's `IMPROVE`.
