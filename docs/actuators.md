# Quasi-direct-drive actuators in the catalogue

Pick the actuator first, then design the joint around it. `pcad.QDD` holds one spec dict per model, by the maker's
code; `pcad.qdd_actuator(QDD["AK70-10"])` (or `ak70_10()`) draws it in its joint frame (output axis +Z, the output
flange face at z = 0, the body toward -Z); `qdd_holes(spec, "output" | "housing" | "rear")` gives the bolt circles
and `qdd_mount_face(spec, "front" | "rear")` the z of the face a bracket sits on. In SolidCraft each inserts by
its code (`AK70-10`, `RMD-X8`, ...). Each is drawn from the maker's datasheet and 2D drawing (no vendor STEP in the
repo), each solid in its own colour: the black anodised (or natural aluminium) can with its machined grooves or
cooling fins, the silver output flange with its chamfered steps and centre boss or bore, the rear cap's cover screws,
the label in its recess, and the connector (a yellow XT30 2+2 with a white JST-GH beside it, a green screw-terminal
block, or a cable gland). `pcad.QDD_LOOK` holds each model's grooves, fins, label band and connector kind (from the
makers' photos, ASSUMED); they all lie inside the drawing's envelope, so no hole, face or frame moves. The quick
`--look` render, the PBR render and SolidCraft (`sc_library`, and `scdesign.Design.shape` for a design's own inserts)
all show those colours unless the program's `COLORS` names the part. Before / after renders of every drawn bought
part: [docs/renders/parts](renders/parts).

A joint sizes itself with the spec's numbers: `ACTUATORS = {"KNEE": {"output": ..., "model": "AK70-10",
"stall_Nm": AK70_10["stall_Nm"], "speed_dps": AK70_10["speed_dps"], "load_Nm": ..., "safety": 2}}` (`stall_Nm` is
the maker's peak torque, `rated_Nm` the continuous one; `MASSES` takes `mass_g`).

| Code | Maker | Peak / rated torque (N m) | No-load speed (rpm) | Ratio | V | Mass (g) | Envelope (mm) | Output bolts | Mounting bolts | Source (read 2026-12-05) |
|---|---|---|---|---|---|---|---|---|---|---|
| AK60-6 | CubeMars | 9 / 3 | 320 | 6 | 24 | 368 | d79 x 39.5 (drawn d76 x 38, from the vendor STEP) | 6 x M3 PCD 20 | 6 x M3 PCD 68, front and rear | [page](https://www.cubemars.com/goods-1142-AK60-6+V11.html), [drawing](https://www.cubemars.com/data/cms/202602/ak60-6-v1-1-robotic-actuator-2d-drawing.pdf) |
| AK70-10 | CubeMars | 24.8 / 8.3 | 480 | 10 | 48 | 621 | d89 x 50.25 | 6 x M3 PCD 25 | 8 x M3 PCD 83, front and rear | [page](https://www.cubemars.com/goods-1031-AK70-10.html), [drawing](https://www.cubemars.com/data/cms/202602/ak70-10-robotic-actuator-2d-drawing.pdf) |
| AK80-9 (V3.0) | CubeMars | 22 / 9 | 570 | 9 | 48 | 490 | d98 x 38.5 | 6 x M4 PCD 28 | 8 x M3 PCD 85, front and rear | [page](https://www.cubemars.com/goods-1195-AK80-9+V30.html), [drawing](https://www.cubemars.com/data/cms/202602/ak80-9-v3-0-robotic-actuator-2d-drawing.pdf) |
| AK10-9 (V2.0) | CubeMars | 48 / 18 | 320 | 9 | 48 | 960 | d98 x 61.7 | 6 x M4 PCD 24 | 6 x M4 PCD 90, front and rear | [page](https://www.cubemars.com/goods-1141-AK10-9+V20.html), [drawing](https://www.cubemars.com/data/cms/202602/ak10-9-v2-0-robotic-actuator-2d-drawing.pdf) |
| GO-M8010-6 | Unitree | 23.7 / 8 (rated ASSUMED) | 286 (30 rad/s) | 6.33 | 24 | 530 | d96.5 x 42.3 (over the ears) | 6 x M4 (PCD ASSUMED 24) | 8 x M3.5 PCD 89 front, PCD 85 rear | [page](https://unitree.com/go1/motor), [drawing](https://aifitlab.com/products/unitree-go-m8010-6-motor) |
| RMD-X8 (Pro 1:9 V2, "X8-25") | MyActuator | 25 / 10 | 254 | 9 | 48 | 710 | d98 x 51 | 3 x M4 PCD 31 (+ 3 x d4 pins) | 10 x M4 PCD 84, front and rear | [page](https://www.myactuator.com/x8-25-details), [downloads](https://www.myactuator.com/downloads-xseries) |
| RMD-X6 (1:8 V3, "X6-8") | MyActuator | 8 / 4.5 | 368 | 8 | 48 | 490 | d79 x 44.5 | 6 x M4 PCD 23 | 6 x M4 PCD 66 front, 6 x M3 PCD 72 rear | [page](https://www.myactuator.com/x6-8-details), [downloads](https://www.myactuator.com/downloads-xseries) |
| GIM8108-8 (GDS68 48 V driver) | Steadywin | 22 / 7.5 | 320 | 8 | 48 | 396 | d97 x 40.5 (over the ears) | 6 x M3 PCD 25 (+ 3 x d4 pins) | 8 x M3 PCD 92, front and rear | [page](https://www.steadywin.cn/en/h-pd-133.html) |

What is ASSUMED (not on the maker's drawing) is marked in each spec's comment in `occ_services/pcad.py`: the
connector / cable-exit position and size on every model, the colours (from the makers' photos), the eared housings
(Unitree, Steadywin) drawn round at their outer diameter, the Unitree's continuous torque and output bolt circle,
hole depths the AK80-9 drawing leaves out, and the RMD-X8's output hole angle. Dowel and locating pins are listed in
the comments, not drawn.
