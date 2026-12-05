# Using Prometheus CAD as an agent

The harness builds and checks the geometry; the agent and the person do the design. The agent writes a build123d
program from the person's brief, builds it, explains what the checks found, and fixes it with them until a full
round is clean.

## Working with a person

1. **Their requirements first.** Before the first build, ask in one round what only they know: how they can make
   parts (3D printer, laser cutter, CNC, a machine shop), who it is for and how it is used, the budget for bought
   parts, and anything they already own. Write the answers at the top of the program.
2. **Show it in their browser.** `python -m cad_bench.studio_view prog.py out/` opens a page that rebuilds on every
   save. Open it for them. They can circle a part and type a change.
3. **Read their marks.** `python -m cad_bench.studio_view next out/ --wait 540` returns the next note: their words,
   the parts they marked, and `images.marked` (look at it). Edit the program, then
   `python -m cad_bench.studio_view wait out/` for the verdict, and
   `python -m cad_bench.studio_view done out/ fb_NNNN "what you changed"` to close the note.
4. **Say why.** `python -m cad_bench.studio_view say out/ "text" --parts a,b` puts a message on the page beside the
   parts. Say each decision as you make it: a part you picked and the one you passed over, a check you turned down
   and why.
5. **Stop at the decisions.** A choice with a cost (a material, a motor, a check made advisory) goes to the person
   with your recommendation before you make it.

## The loop

`python -m cad_bench.doctor` once per machine. Then follow
[occ_services/agent_instructions.md](occ_services/agent_instructions.md), step by step: requirements before parts,
interfaces first, electronics with the mechanics, one build a round, every blocking item fixed or explained.

A round: `python -m cad_bench.agent_build prog.py out/ --log=out/rounds.json 2>/dev/null | head -60`. The quick tier
takes seconds to a minute; add `--full` before you call a design done. Rounds run in a warm worker, so an edit
recomputes only what it touched.
The round's first line is `look: out/look.png (N s)`: the parts as built, shaded in the look tier's five views,
written the moment the geometry exists, before the checks and the review sheets. Open it at once: a wrong shape is
edited now, not after the checks. Then each check's findings stream in as the check lands, the fast ones first
(`check NODE (N s): BLOCK ...`, at most 12 lines), then `checks: all N done`, then the verdict JSON: a blocking item
seen early can be fixed while the slow checks finish. An agent's round opens no browser tab (no terminal: it is
unattended); the viewer's address is in the verdict (`viewer`), and a viewer with no page open exits after 20 min.

Everything a program can declare (joints, motion, loads, bolts, materials, requirements, electronics) is documented in
[occ_services/ai_prompts_v2.py](occ_services/ai_prompts_v2.py). The examples in `cad_bench/projects/` show each
declaration in use. Read them for the idiom, but start every design from a blank file: an example's numbers belong
to another brief.

## Rules

- Never turn a check down to reach zero. Turn it down because it does not apply, and say why in `CHECKS`.
- Every bought part is the real one: a `board()` catalogue part, or drawn from the maker's drawing. Never a bare box.
- Judge the look before calling it done: `python -m cad_bench.agent_build prog.py out/ --look` renders in seconds.
