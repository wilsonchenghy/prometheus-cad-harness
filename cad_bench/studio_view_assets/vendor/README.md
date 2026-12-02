# Vendored for the Studio viewer (offline; no CDN)

- `three.module.min.js`, `OrbitControls.js`, `GLTFLoader.js`, `BufferGeometryUtils.js`, `RoomEnvironment.js`: three.js
  r160 (`npm pack three@0.160.1`: `build/` and `examples/jsm/`), MIT, `three.LICENSE.txt`. One edit: GLTFLoader imports
  `./BufferGeometryUtils.js` (was `../utils/BufferGeometryUtils.js`).
- `fonts.css`: IBM Plex Sans / Mono (and Rajdhani) as data URLs, SIL Open Font License 1.1, the same file the PCB
  harness's viewer ships.
