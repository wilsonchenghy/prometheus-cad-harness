# Vendor CAD models (purchased parts)

Purchased, already-assembled components are used as the manufacturer's / upstream CAD model, not re-modelled.

| file | part | source | licence |
|---|---|---|---|
| `STS3215_03a.step` | Feetech STS3215 servo (LeRobot SO-100 / SO-101) | TheRobotStudio/SO-ARM100, `STEP/SO100/STS3215_03a.step` | Apache-2.0 (`LICENSE-SO-ARM100`) |

`pcad.sts3215()` returns this model in the servo's joint frame (output axis +Z, horn face z = 0, body toward -X).
The simplified envelope (`sts3215(official=False)` / `sts3215(clearance=...)`) is kept for cutting clearance
pockets and keep-outs; it contains the official model entirely (0.22 mm3 outside, same bounding box).
