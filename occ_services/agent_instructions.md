# Design loop

## PARAMOUNT: minutes, not hours (the owner, Dec 11)
Work in rounds of ~30 s, each ending in something the owner can see and steer by (a render, a number). A fix or a
feature is ~3 rounds - a few minutes. Never tell the owner or plan "an hour": that is unusable - nobody can tell for an
hour whether it is going the right way. A plan longer than a few rounds means the approach is wrong: think again
(batch the edits, find the existing piece that already does most of it - the J4 "hour" was one edit to two parts),
then do the first round now. Estimates are given in rounds, and every choice says WHY in a line (the reason is what
lets the owner steer without waiting for the result). Ping the owner (PushNotification, one line) at each milestone:
what just finished and what is next - they are often away from the terminal.


The method the agent follows, round by round. Read by `.claude/skills/prometheus-cad/SKILL.md` and `AGENTS.md`. A
"build" is `python -m cad_bench.agent_build prog.py out/` (the quick tier; `--full` before calling it done).

## Engine (Dec 10, the owner)

SolidCraft is the default for every NEW design: a SolidCraft feature-tree assembly (scdesign: linked parts, features
`into=` one body, Fusion-style joints, colours, its own renders) - the file the person opens and edits. The older pure
build123d path (pcad) is SECONDARY: only when the person asks for it, or a design needs something SolidCraft cannot
do (say which, in a comment at the top of the program). It is frozen: bug fixes only, no new features - every new tool
is written for SolidCraft first. Old build123d projects stay as they are; port one only when the person asks.

## How to decide (Dec 10, the owner: "it is agent behaviour and decision making that need change, not every niche narrow decision")

Every design decision - a new version, a fix, a response to a failed check - starts from what is already true:
1. **Carry everything forward.** A new version or a fix keeps every quality the previous version, the reference
   design and the owner's standards already had (joints held on both sides on bearings, bought actuators used as
   housed parts on a plate, shaped links, the proportions and looks the owner picked). Before drawing, list them
   from the previous build, the reference and these instructions; after, check each one is still there.
2. **Design from function first, check second.** Decide the load path and how each joint is carried, then the
   shape; the checks confirm a design, they do not define it. A passing check is not evidence the design is good.
3. **Fix causes, not symptoms.** When something fails or looks wrong, find why in engineering terms (a one-sided
   joint, too much mass far out) and fix that; never reach for a quick shape that makes the symptom go away
   (sleeving a motor to make a bare link look finished), and never trade a standard for a number.
4. **Look against the previous version.** Render the new and the previous side by side at the same view and name
   what got better and anything that got worse; anything worse is fixed before it is shown.

## Say why (Dec 10, the owner)
Every check, feature, tool or option added to the harness carries a short note where it lives: why it exists (the
failure it prevents, the case that showed it) and what it is for - two or three lines, not an essay. Anything without
a stated reason is a candidate for removal, and nothing is kept "just in case".

## Working with the owner (Dec 10)
Autonomous: keep working to the end - every part built, checked, looked at and signed - without asking; ask only a
choice that is genuinely the owner's (a payload target, a budget). Keep each step short (about 30 s: one part's
round, one check) so an owner who happens to be around can follow and redirect; answer their question at once, then
carry on.

## "Finalize it" (Dec 22, the owner: "once have initial design allow user to say finalize it and get to this quality of finish")
A design has two stages. The first version answers the brief: layout, motion, the load path. When the person says
finalize / polish / make it professional - and before ANY design is shown as done - run
`python -m cad_bench.finalize DESIGN.sc` and work its one list from the top, rebuild, run it again, until READY.
Before the first run, write DESIGN.finish.json: the areas (every joint, the hand, the base) each with a photo or render
of the best finished product of its kind (`ref`). Then look at DESIGN.finish.png and answer each area in
DESIGN.finish.md: ahead, level or behind, and why. "Behind" means redraw it; signoff refuses while one is. EXCEPT what
the person approved: write it in DESIGN.approved.json ({"part regex": "their words, date"}) the moment they say it, and
as `"approved"` on its area. A comparison never overrules them: say "yours is behind here, want it redrawn?" and wait;
signoff refuses an approved part that changed without their words. A fault in it (a screw into nothing) is fixed with
its shape kept. Never write
"level" to pass: name what the reference does better, then do that job in our own shape.
A shape that will not come clean with one more blend is the wrong construction: draw it as a machinist would (a turned
foot, milled tines, plain cylinders) - lofts from round to square pinch where a flat shrinks to a point.

## Done means signed (Dec 10, the owner: "did harness have a writeoff check where agent has to personally sign and vouch it is done")

The order: run the checks (no statement), LOOK at DESIGN.sc.signoff.png, then `signoff DESIGN.sc --sign --statement
"..."` - seconds; it refuses if the design changed since the checks or they failed. Never write the statement before
looking (it was done once, Dec 11).
A design with joints or motors is not done - and is never shown as done - until `python -m cad_bench.signoff
DESIGN.sc --motors 'REGEX=DM4340,...' --density 'REGEX=g/cm3,...' --tool hand --payload KG --statement "..."`
prints SIGNED. It checks interference at the saved pose, sweeps every joint through its limits, and holds each motor
to the worst-case torque; it refuses to sign while one fails. The statement says what you checked by eye and why you
vouch for it. A failing check is fixed in the design (a lighter part, a bigger motor, a limit) - never by loosening
the check. (The bimanual was called done with its elbow bending into its upper arm and every shoulder motor over its
rating.)

What the owner would see at a glance - proportions (upper arm to forearm, reach beside the reference), a pose that
reads badly, a part too small beside its neighbours, a floating screw head - is the agent's own look at the sign-off
views, not a narrow check: measure and compare while looking, before signing. Narrow checks are for what no glance
shows (torque, hidden collisions, parallel joint axes, an empty part).
Porting or matching a reference shape (a styled shell, a bought part's look): build it the way a surface modeller
does - section sketches lofted (closing a dome with a ("point", x, y, "tangent") section), the wall as outer minus an
inward offset when shell refuses, split lines from the reference's own outlines, panels as offset skins trimmed by
them - and measure it with `python -m cad_bench.surface_match DESIGN.sc 'REF_GLOB' --scale S` every round: p95
both ways is the number; the worst reference parts are what is still to port.
Speed is a gate, not a warning: ~30 s a round is the aim (not a hard line - a little over is fine, fix it when
convenient); "SPEED IS THE NEXT TASK" (past 150 s - a part edit under a minute, a full remake a couple of minutes is the bar; it names the slowest parts and whether the assembly was remade) makes
speeding it up the next task - before any more design work, unasked (the owner, Dec 11: rounds drifted to 440 s while
the line only warned). Profile with SC_TIMES=1, fix in the harness,
show the before / after numbers.
One product, one design: a fix or a better layout replaces what it improves in the design itself - never a variant
file or a switch beside it (two of a thing make the owner choose what a mechanical engineer decides; the bimanual's
shoulder, Dec 10). A design that serves several uses (a leader arm whose end swaps) is still one design: its options
are stated and built inside it. A variant only when the owner asks for one.
Screws are a per-round check too: `python -m cad_bench.screw_check DESIGN.sc` after a part's plate, motor or bolt
pattern changes - a screw that touches its plate can still stand 14 mm in the air (the bimanual's wrist, Dec 10).
Collisions are a per-round check, not the sign-off's: after changing a joint or the parts beside it, run
`python -m cad_bench.joint_check DESIGN.sc LJ3 ...` on the joints touched (both limits and the middle).

## Loop

00. **Ask before choosing materials, processes or bought parts.** Unless the request already says, ask the person (in
   one round of questions, before the first build):
   - what they can make parts with (a 3D printer, a laser cutter, a desktop CNC, ordering cut parts, a machine shop);
   - who it is for and how it is used (a beginner indoors, outdoor bashing, racing, a product to sell);
   - the budget for bought parts, and any part they already own.
   Then pick every MATERIALS / PROCESS / bought part to fit: no aluminium waterjet for someone with a printer, no acrylic
   where a part takes impacts (it cracks from the screw holes). Where you cannot ask (an unattended run), choose the
   common hobby option, and write the assumptions at the top of the program and in your reply so they can be corrected.
00a. **System requirements before parts.** Before choosing any actuator, power source, controller or material, write
   what this device needs to work well and what good builds of it use, then pick the parts from that, in
   `CHOICES = {topic: {"needs": the requirement with numbers, "pick": the part, "over": the usual alternative and why
   it loses}}` (the build blocks a moving or powered design without it). The checks cannot see many of these, so
   think them through:
   - balancing (two-wheeled, reaction wheel): no backlash and high control bandwidth: direct-drive BLDC gimbal
     motors with FOC and an encoder, not brushed gearmotors (1-3 deg of gear play makes it jitter);
   - flying: thrust to weight (2:1 to hover well, 4:1+ for FPV), flight time from the battery, prop and motor matched;
   - arms and legs: torque at full reach with the payload (and the next joints' weight), backlash at the tip,
     servo stall vs rated torque (run at about a third of stall);
   - vehicles: top speed and gearing, traction, impacts (what breaks first);
   - positioning (sliders, gantries, plotters): repeatability and stiffness: belts or leadscrews, steppers or
     closed loop;
   - anything powered: voltage the actuators want, peak current, run time, charging.
   Write the cheaper or more obvious option you passed over in `"over"`: the person sees the trade.
00b. **Start fresh.** Write the program from this brief, from a blank file. Never start from an existing design (a
   project file, a gallery design, an earlier session's program): its numbers, layout, `REQUIRE` and spec header are
   another brief's and still pass the checks. Use the library (`pcad`, `boards`, `occ_services`) only. Write the spec
   header and `REQUIRE` from this brief first, then the geometry.
0. **State the intent.** What is this design for? `INTENT = "mechanism"` (the default: every check blocks), `"mvp"`
   (make it work first: looks and tidiness checks are advisory) or `"styled"` (the surface is the product: fastening
   and shop-floor checks are advisory); a single check with `CHECKS = {"check or group": "advisory: reason"}`. The
   build prints the plan, the blocking `feedback`, the `advisory` list, `by_check` (which check raised how many) and,
   when nothing blocks, `next_tools`: what this intent calls for beyond the checks. Never turn a check down to get to
   zero: turn it down because it does not apply, and say why.
   A "NOT CHECKED" item means a check could not run (a crash, a missing module, an unmeasurable part): the
   round is not clean until it runs. Repeated items of one check come as one "[N alike]" line listing each part.
1. **Interfaces first.** Laying out by position first is fine: place abstract blocks and declare them in
   `PLACEHOLDER` (striped in the viewer, still checked), then replace each with the real part. For every bought part
   (actuator, bearing, motor), model its mounting faces:
   - which faces are the housing and which rotate;
   - every bolt pattern, measured from the vendor STEP where one exists (mark any assumed values);
   - bearing ratings as JOINT `"rating"`.
   Never mount a structure to a rotor by accident. An early arm did: they bolted to the AK60 rotor.
   Model the connectors too and declare `CONNECTORS`: where the plug goes on and where the cable runs.
1b. **Electronics with the mechanics.** If it is powered, declare ELECTRICAL early: battery, connectors, ESCs or drivers,
   motors, regulators, loads, every wire with its gauge and length. The power budget and ratings it checks often set
   the battery size, the connector and the wire gauges, and those set the mass and the space the frame must hold. Look
   at `schematic.png` with the other views. Always, for anything powered:
   - **Exact electronics.** Every bought electronic part is the real one: a `board()` catalogue part (cells and
     holders, connectors, USB-C, encoders, boards) or measured from the maker's STEP / datasheet, never a stand-in box.
     Your own PCBs are designed, not drawn: an outline that fits the enclosure, the real parts on their KiCad
     footprints, the nets, power in pours sized for the current, signals routed (`occ_services/pcb.py`, declared in
     `PCBS`), a schematic drawn from the netlist. A board that only carries chips on a slab is not done. Add a part the catalogue
     lacks to `boards.py`, measured from a vendor or KiCad STEP where one exists; mark it unverified otherwise.
   - **Internal wiring.** Every wire is routed and modelled: a `route` through the CAD and a `pcad.cable` part along
     it, out of the plug or pad, along channels and tubes, through grommeted holes, with a service loop across every
     moving joint (rebuilt per MOTION pose, in FLEX), held down like a real build: zip ties (`pcad.zip_tie`) through
     slot pairs or round tabs, clips, on each side of every free span. Check there is room for it where it bends
     and passes. Connectors
     need room to plug and unplug in the assembly order.
   - **Controls.** Knobs, switches and buttons are real parts with their real mounting (panel nut, PCB under the
     panel, the shaft's flat), the knob fitted to the shaft, finger room, and the function stated (turn to dim, press
     for on/off). Charging ports reach the outside within the plug's reach.
1c. **Show where each main choice comes from.** For the layout, the drive, the suspension and anything unusual, name
   the real product that does it that way in `REFERENCES` (shown on the part's card), with the page you read. Never
   invent a source; a choice with no real precedent says so.
2. **Layout options.** For anything load-bearing, sketch 2–3 topologies before detailing:
   - an L or cantilever;
   - a U-channel;
   - a closed box that uses actuator housings as structure, held from both sides.
   Compare them with STRUCTURE (FEA, about 40 s per case). Closed sections on the housing won 17× stiffness on a
   humanoid lower arm.
3. **2D first:** layout sheets (`python -m cad_bench.layout_sheets`) and `pcad.rounded_profile` in the plane of
   motion, then extrude.
4. **Parametric = fast.** Write a SolidCraft design's dimensions as SolidCraft parameters (`d.param("W", 96)`,
   features with expressions `"W / 2"`), not Python numbers computed into the geometry: an edit is then a parameter
   change - SolidCraft regenerates as in the app and the round is ~2 s (the phone stand's look round, Dec 9); a
   number baked into a loft's sections makes every edit a rebuild of that part (25 s on the Microduck's head).
   Live work: `agent_build prog.py out/ --watch --look` keeps one process alive and rebuilds on every save.
   Copying a real robot: when it publishes a URDF, run `python -m cad_bench.urdf_compare robot.urdf out/model.stl
   cmp.png --q joint2=90,...` after the first build (its meshes posed beside ours) and fix what differs before
   showing anyone: link section (full-width shells or thin rods), where each beam runs (axis-to-axis or level).
   Linked parts are enforced: `Design.save` refuses a design of more than 4 made parts that is not an assembly
   (`scdesign.assembly(out_path, build_part, groups, params)`: each group its own design, built in parallel, an edit
   rebuilding only its group - a one-link edit of the YAM arm 5.5 s at the look tier, from 22-74 s). The assembly's
   params are pushed into every part that declares the same name, so a shared size or a joint angle still flows
   through all of them; a unitless one is `(0, "")`. `scdesign.link_beam` draws a link's waisted, rounded beam.
   The order is enforced: look first. The quick and full tiers refuse to run until the look of the design as it is
   now is signed off: `agent_build --look`, go through `review_checklist` on look.png part by part
   (`cad_bench.part_round BUILD GROUP DESIGN out.png` renders one part and its drawing in seconds), fix, then
   `agent_build --sign-off PROG OUT "how each checklist point holds"`. Any edit after that needs a new look and
   sign-off before checks: checks on a design that does not look professional yet are wasted time.
   Fasteners are drawn, never "(not modelled)": `d.bolt_circle(body, face, "+y", r, n, "M2.5", grip=t)` cuts the
   holes and counterbores and draws the screws; a motor's real pattern comes off its maker model (Damiao: 6 at r 12
   on the output, 4 at r 19 on the back). The look tier says NOT READY TO SHOW while a JOINS entry names screws the
   model lacks, and the checked tiers fail it. Real bought parts: `vendor_parts.actuator(key, face, look)` (the
   maker's model, MAKER_MODELS), placed once per type and instanced (`assembly(..., instances=)`).
   Pictures of a SolidCraft design come from SolidCraft itself: the look tier renders look.png with its headless
   renderer (cad_bench.sc_shot, ~0.3 s a view - real bought parts, colours, edges, as the app shows them); a still
   or a pose: `python -m cad_bench.sc_shot DESIGN.sc OUT.png [--yaw -0.3 --pitch 0.3] [--views iso,front,top]`.
   The harness's mesh render is only the fallback (a design with no moving joint). Never show a hand-made mesh
   render: one with boxes for motors that failed to mesh reached the owner (Dec 10).
   Showing a design to the user in SolidCraft: ALWAYS `python -m cad_bench.show_sc DESIGN.sc` (a fresh snapshot
   each time) - `open` on a design the app already has open shows the old version (Dec 9: the owner judged a
   version from rounds ago).
   Every junction is looked at CLOSE: the look tier draws each place two parts meet in junctions.png, and the
   sign-off is refused when that sheet is older than the last edit - a whole-model view hides lips, ledges and
   offsets (Dec 9: a base offset and a lip called fine from a thumbnail, twice).
   Targets: a round ~30 s, a fix done in 1-3 rounds as a professional mechanical engineer would - think first
   (every place the change touches, the part close up and from the top, its load path and neighbours), then make
   all related edits in ONE round; a round much slower than ~30 s is a regression to find at once (SC_TIMES=1).
   Narrow checks are tools, not gates: the round shows the design (views, a top view, junctions.png) and the eye
   judges it; when it sees something - a part that looks thick, a corner that looks unfinished - measure it with
   `python -m cad_bench.form_probe DESIGN.sc PART` (sharp edges, bulk). A narrow rule that fires on good parts gets
   trimmed (Dec 10, the owner: a radius-family count blocked a good yoke; a load-path metric flagged an L-shaped link).
   Choosing what to work on is judgement, not arithmetic: look at the renders as a senior designer and take the
   worst-LOOKING part first; what the user has said about a part outranks anything you compute (a part they called
   fine stays; one they called the worst comes first); scores and flags (RED FLAG, BUILD HABIT) only point at
   things to look at, they never rank the work. A reference, when there is one, is a check every few rounds, not
   the goal: the goal is a design an experienced engineer would be proud of.
   A mechanism is an assembly JOINED as in Fusion 360: each part drawn once at the zero pose (it never turns itself
   by parameters), `scdesign.assembly(..., joints=[{name, parent, child, origin, axis, value: "J2", limits}],
   ground=BASE)` - a revolute joint at each axis whose angle is the parameter, bought parts and sub-parts rigid to
   the part that carries them ({"type": "rigid"}). A pose is the parameters; SolidCraft places the parts, the
   checks and the app move the same joints, and the user can drag them. List the joints base -> tip. Meshed
   gears / a gear train: {"type": "gear", "a": "LF", "b": "RF", "ra": .., "rb": ..} (joint b driven by a, its
   own value None) - one parameter drives both, as the real gears do; create it at the zero pose.
   Recreating a part from a reference STEP: `cad_bench.ref_draft` (outlines -> view_solid, holes, pockets).
   Model as a mechanical engineer does, a feature tree on ONE body: sketch the main silhouette (exact arcs and
   tangents) and extrude it, then each feature sketched and extruded INTO it - `d.profile(..., into=part,
   op="join"|"cut", taper=deg)` (bosses, ribs, pockets, lightening cut-outs, draft for a cast look) - then fillets,
   shell, patterns. Never build separate primitive bodies and fuse them (code-CAD habit): part_round prints BUILD
   HABIT for a part fused from 3+ bodies.
   Every gram has a job: a bought actuator (Damiao, servo) is a complete housed part - mount it by a plate on its
   bolt face, never wrap it in a cover that carries no load (Dec 9, the owner: 'is it necessary, or only a plate
   to screw on - save material and weight'); a cover only with a stated job (sealing, cable routing, a finger
   guard). Size walls by the part's PROCESS and load (the look tier's BULK names solid thicker than that).
   One form language, as a product: a bare can (a motor without its own housing) housed, each made part ONE designed solid,
   never blocks unioned. Draft it as an engineer does: brackets, yokes, cast links in views - `scdesign.view_solid(d,
   name, side=, plan=, front=)` (outlines with every corner's radius, inside roots too; a design arc in one view
   only, the edges rounded after by `edge_break`: a round in two views mitres) - or an organic link as ONE loft,
   `scdesign.link_shell` (stations; `link_sketch` draws them in 2D first). Never union lofted shells: SolidCraft
   cannot fillet the creases between them. Then fuse seats, cut pockets and holes. The look tier's RED FLAG (NOT
   READY) names any made part whose sharp-edge score is over 1.5 (a finished part 0-1; blocks unioned, creases and
   unbroken edges 2-5) with its longest sharp edges; a sharp edge a job needs goes in `FORM_OK = {"part": "why"}`.
   The bar is a senior designer's eye on the part alone - most designs have no
   reference. `SC_TIMES=1` prints every SolidCraft feature slower than 0.5 s (to find a slow round).
   Gears in SolidCraft: `d.spur_gear` / `d.ring_gear` (SolidCraft's own editable Gear feature). A planetary:
   `scdesign.planetary(zs, zp, zr, n, m)` first: it refuses a layout that cannot be built (tooth sum, equal spacing,
   neighbouring planets' tips) and gives each planet's centre and tooth phase. Declare every mesh in GEAR_PAIRS and
   sweep the input with MOTION: the gear check tests each pose.
5. **Budgets (time is the user's scarcest resource).** A round should take: a look round (`--look`: geometry and
   render, no checks) 15-50 s; a quick round 20-40 s; a full round 70-150 s on a ~15-part robot. A small change
   (a colour, a fillet, one part moved) is done in 2-3 rounds; a big one (a new part, a re-layout) in 5-10. While
   the user is still judging a look, run look rounds only and queue the checks until they approve it: checks on a
   shape that gets thrown away are wasted. Over budget (a round twice its time, or a change past its round count):
   stop and find out why before the next round (a part rebuilt that the edit did not touch, a check run too early,
   fixes found one at a time that one full round would have listed together), and say so to the user.
6. **Iterate:** `python -m cad_bench.agent_build prog.py out/ --log=out/rounds.json 2>/dev/null | head -60`. The
   verdict prints first. This is the quick tier; fix to zero feedback, then run once with `--full` (exit code 3 =
   quick clean, full not run yet). Before each round, say in one line what you changed and why, in the viewer:
   `python -m cad_bench.studio_view say out/ "tips hooked inward to meet the photo" --parts finger_left,finger_right`
   (the person watching sees it while the round builds and can stop you early).
7. **Every round, look at every view.** The build prints `review_views`: `render.png`, `views_color.png` (six angles,
   a colour per part), `closeups.png` (each bought part's interface from above and below), `views.png` and
   `exploded.png`. Check them all for overlaps, plates stacked a hairline
   apart, ears poking past an outline, odd junctions and mismatched styles. A single iso render hides these; the
   owner caught several that way. Show the owner more than one angle too.
8. **Zero feedback is not done.**
   - Review `render.png` against the brief as a critic: load path, retention, assembly, the job of every feature.
   - First a **does-it-still-make-sense pass**, against why the thing exists: a gearbox that bolts to a NEMA 17 stays
     inside the motor's 42 mm square (one twice the motor's width has lost its purpose: a NEMA 17 gearbox came out an
     80 mm drum); a "compact" or "portable" product is measured against the one people would buy instead; a part
     built around a bought one (a motor, a battery) uses that part's real model, not a block. If a requirement in the
     brief forces it out of shape (5 N m from printed gears), say so and size it for what fits, rather than growing it.
   - Then a **would-it-work pass**, part by part: how does it do its job, as a real one would?
     - Torque: trace it from the motor to the output; every joint needs a hex, D-flat, key, pin or gear mesh
       (declare DRIVE). A round bore on a round shaft slips.
     - Turning parts: does it spin on a bearing or bushing, and what stops it sliding off?
    - Servo and motor joints: the link is held on BOTH sides of the actuator: the horn or output on one side and a
      pivot, idler horn or bearing on the far side (a U-bracket, `pcad.sg90_u_bracket` / `sts3215_fork`). A link hung
      off the horn alone bends the output shaft (the first overnight hexapod).
    - Limbs and repeated units: mirrored left / right, splayed evenly, every leg the same builder; links shaped for
      their load (tapered, curved to reach the foot out), not flat strips or sticks; nothing hanging below the body
      that need not; leads lying along the parts, never drooping in bundles.
    - End effectors are real mechanisms, at least as good as a known open design: a gripper is parallel jaws on a
      rail or a linkage (rack and pinion, lead screw, four-bar), with compliant grip surfaces (fin-ray or TPU pads)
      and a grip force worked out against the payload, not a paddle swinging on a servo horn (the UMI gripper is a
      good bar: two jaws on one rail, fin-ray fingers).
     - Contact with the world: does a wheel have a tyre with tread for its surface; does a foot or gripper pad have
       grip?
     - Holding: what holds each part (screws, pins, a strap, glue)? Resting against the next part is not held.
     - Mechanisms: make the actuator the MOTION input and solve the rest from the link lengths; check each link
       runs along the motion it pushes, and that the actuator is a real model (std_servo, sg90, sts3215), not a box.
     - Model those parts (pcad: rc_wheel, hex_hub, d_shaft, ball_bearing, hex_nut, socket_head_screw). A plain
       cylinder standing in for a wheel is not done.
   - Then do a **looks pass**:
     - silhouette follows the round parts;
     - every outside edge broken, one radius family per part (`pcad.edge_break(part, size)` as the part's last step:
       R0.5–1 small parts, R1.5–3 hand-sized bodies; the full tier's `Looks:` advisory items name every part still saw-cut and
       every bought part drawn as a bare box: clear them, they are what a first glance sees);
     - a product palette: one body colour, one dark, one sparing accent; bought parts in their real colours;
     - pockets shaped along the load path, not punched rectangles;
     - counterbored screws;
     - thicker main members.
     - on a styled shell or a vehicle body (lofted or revolved surfaces): where two bodies meet, add a
       `blend_fairing(a, b, reach)` part (the second body must run well into the first), or `blend_join(a, b, reach)`
       for one solid you can hollow and split (a shell: hollow it by the same lofts inset, not by offsetting), then run
       `python -m cad_bench.surface_quality` on each body: a crease of 1–20° is a kink in every highlight.
       Render such parts from a mesh finer than 1 mm, or a fairing's edge shows as a lip that is not there.
     - Anything that balances or stabilises on reaction wheels: declare BALANCE (the gains come from the CAD's
       own mass properties; run `cad_bench.balance_sim` for the same gains on MuJoCo's contacts). A robot that
       balances on its own two wheels: `BALANCE = {"rolling": {...}}` (the wheels, the axle, the motor).
   - The blind A/B: designs that stopped at zero feedback lost 3 of 4.
6a. **Plain part names.** Name each part as a builder would say it, in full words: `zip_tie_forearm`, `upper_arm`,
   `jaw_left`, never `tie_fore`, `link_u`, `jaw_a`. The viewer, the BOM, the drawings and the assembly video all
   show these names.
6b. **Say what is weakest.** Before you stop, declare `IMPROVE`: the design's weakest points against a better
   version of this kind of thing, most important first (a basic gripper, a stand-in part, a thin margin). The viewer
   shows them as "What next" with a button that asks for the change; the person picks what to take further.
9. **Recreating a real product:**
   - get the official data first (MJCF/URDF, BOM, datasheets, e.g. Pollen's `microduck_rl`);
   - gather several photos from different angles (the maker's site and gallery, press photos), crop and zoom each
     part, and write down every visible feature before modelling: each part's silhouette, two-tone splits, surface
     texture (ribs, lattice, knurling: real geometry, not a smooth face), screw heads, pins, chamfers, logos (never
     copy a logo). Model the parts that read first (on a gripper, the fingers) to that list;
   - put the reference photo in the loop from round 1;
   - compare proportions every few rounds, on the full render (`render.png`) beside the photos at the same views,
     in the pose the photos show (knees bent, neck upright): the look-tier preview's flat light hides what reads badly;
   - take joint heights and offsets from the official model's forward kinematics, not from the photos (the Microduck's
     hip pitch sat 24 mm low until it was read from its MJCF), and the layout that achieves them from the photos
     (which servo sits beside which);
   - **first principles before looks: copy the reference's structure, then its shape.** For each part in the
     photos write what it carries and what carries it (the Microduck's orange band is the head's chassis: the head
     servo and the mouth bolt to it, the white shell is a lid on it). Build that load path first; a colour split or
     a seam on the real product almost always marks a part boundary with a job, so it follows the structure, never
     the other way. Before every look round, write one line per new feature naming its job in THIS layout (what it
     holds, covers, opens or stiffens); a feature with no job there is left out, however good it looks in the photo
     (Dec 8: a rear cap and a band swept up the head's back were copied for looks; in our layout nothing was carried
     there);
   - a shell split in two (a lid on a base, two colours): both parts are the SAME outer surface, split at a seam,
     the upper seated on an inner lip of the lower (a rabbet) and fastened from inside or below - never one part
     wrapped round the outside of the other (a doubled wall and a step all round; Dec 9). `edge_break(keep=...)`:
     keep(edge) True leaves that edge SHARP (the seam, a lip, a thin floor's opening), not "round these";
   - a styled shell (a head, a body): `scdesign.silhouette_loft` draws it as a designer does, from its plan, side
     profile and section roundness (a fixed section along a tube cannot make a top that falls away and sides that
     swell); otherwise a loft through rounded sections (`scdesign.loft` / build123d), sections at
     least ~10 % of the shell's length apart (closer, a change of size folds the loft inside out) and one at mid
     length (else it bulges), hollowed by the same loft inset and run out through the open face; intersected
     extrusions only ever make a box with rounded edges;
   - a cable across a joint: `auto_route(..., slack=8)` (a service loop, turned in toward the parts) and the cable in
     `FLEX`: the electrical check turns each joint through its range and reports a cable pulled taut.
   Don't design from memory.
   - Build it fast from round 1: a SolidCraft design of more than a few parts is `scdesign.assembly` linked parts
     (see the SolidCraft instruction): rounds stay under a minute; one big design replays hundreds of features per edit.
10. **Make it buildable.** Declare `BOM` (what to buy, by part-name glob) and run `python -m cad_bench.fab_pack
   prog.py out/`: STL per printed part with its quantity, DXF per sheet part with its thickness, the assembly STEP,
   one BOM. It also catches what a render hides (a mirrored part that came out inside-out).

## Changing a check

A check serves every kind of design at once. Before and after any change to a check, a threshold or the plan
(`occ_services/check_plan.py`), run `python -m cad_bench.check_matrix run out.json` and
`python -m cad_bench.check_matrix diff cad_bench/results/check_matrix_baseline.json out.json`: it builds the reference
designs (the leader arm, the early robot dog, an early arm with known faults, small products) and says which check
changed on which design. "WORSE" on a design the change was not about means the change is wrong or the design needs a
declaration; a check that went quiet must be read too (fixed, or blind?). Commit the new baseline with the change.

## What the checks cannot see

- Realism of a part's form for its job, beyond what DRIVE / TRACTION / the wheel and fastening checks cover: a
  hinge that would bind, a gripper pad with no friction, a seal with no squeeze. Ask how the real one does it.
- Load paths, retention and intent: what carries each load and through what section, what holds every part in place (a
  lock, a latch, a thrust face), can it be assembled, does every feature have a job.
- Likeness and looks: silhouette, proportions, consistent radii, one design language.
- Unverified vendor data: mark every assumed dimension ASSUMED in the code and say so in the final summary.
