// Prometheus Studio viewer: the design live in 3D, its checks, and feedback by drawing on it.
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { GLTFLoader } from './vendor/GLTFLoader.js';
import { RoomEnvironment } from './vendor/RoomEnvironment.js';
import { mergeGeometries } from './vendor/BufferGeometryUtils.js';

// ------------------------------------------------------------------------------------------------ utilities
const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const TOKEN = document.querySelector('meta[name=studio-token]').content;
const esc = s => String(s ?? '').replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const fmt = (x, d = 1) => (x == null || isNaN(x)) ? '-' : (+x).toFixed(d);
// versions as people count them: a real change (the first build, a chat edit, a restore) is the next version; slider
// moves are edits within it ("Version 2 · edit 3"). Each build keeps its own number underneath (Undo steps one back).
const vnames = { len: -1, m: new Map() };
const vname = n => {
  if (n == null) return 'Version -';
  const vs = (typeof state !== 'undefined' && state.versions) || [];
  if (vnames.len !== vs.length) {
    vnames.len = vs.length; vnames.m.clear(); let k = 0, e = 0;
    for (const v of [...vs].sort((a, b) => a.n - b.n)) { if (v.source !== 'params' || !k) { k++; e = 0; } else e++; vnames.m.set(v.n, [k, e]); }
  }
  const [k, e] = vnames.m.get(n) || [n, 0];
  return 'Version ' + k + (e ? ` · edit ${e}` : '');
};
const isEdit = n => (vname(n), (vnames.m.get(n) || [0, 0])[1] > 0);
const vshort = n => isEdit(n) ? 'Edit ' + vnames.m.get(n)[1] : vname(n);
// "GLIDE_T = 1.61, DOWEL_D = 10.2" -> "Glide thickness 1.61, Dowel diameter 10.2"
const editLabel = l => String(l || '').replace(/\b([A-Z][A-Z0-9_]+) = /g, (_, n) => prettyParam(n) + ' ');
// a part's program name in words (output_pin_1 -> output pin 1): the name stays the key everywhere else
// a program's names in plain words: leg_fl -> "Front left leg", rail_lumbar -> "Lumbar rail", SEAT_T -> "Seat thickness"
// (a name already written for people, with capitals or spaces, stays as it is)
const WORD = { str: 'stretcher', blk: 'block', brkt: 'bracket', bkt: 'bracket', mtr: 'motor', mot: 'motor', dia: 'diameter', thk: 'thickness',
  len: 'length', rad: 'radius', pos: 'position', ht: 'height', ctr: 'centre', ofs: 'offset', sep: 'spacing', num: 'count', ease: 'edge rounding',
  pcb: 'PCB', usb: 'USB', led: 'LED', bldc: 'BLDC', imu: 'IMU', esc: 'ESC', lipo: 'LiPo', tvc: 'TVC', cg: 'CG', fov: 'FOV', rpm: 'RPM' };
const SIDE = { f: 'front', b: 'back', l: 'left', r: 'right', u: 'upper', fl: 'front left', fr: 'front right', rl: 'back left', rr: 'back right',
  bl: 'back left', br: 'back right', lf: 'left front', lb: 'left back', rf: 'right front', rb: 'right back' };
const PLACE = /^(top|bottom|upper|lower|inner|outer|mid|middle|centre|center|side|rear|front|back|left|right|lumbar|base)$/;
const DIM = { t: 'thickness', h: 'height', w: 'width', d: 'diameter', l: 'length', r: 'radius', n: 'count' };
const cap1 = t => t.charAt(0).toUpperCase() + t.slice(1);
function pretty(n) {
  n = String(n).trim();
  if (!/^[a-z0-9_]+$/.test(n)) return n.replace(/_+/g, ' ');
  const [head, ...rest] = n.split('_').filter(Boolean), pre = [], post = [];
  let num = '';
  for (const t of rest) {
    const m = /^([a-z]{1,2})(\d*)$/.exec(t);
    if (m && SIDE[m[1]]) { pre.push(SIDE[m[1]]); num = m[2] ? String(+m[2] + 1) : num; }
    else if (/^\d+$/.test(t)) num = t;
    else if (PLACE.test(t)) pre.push(t);
    else post.push(WORD[t] || t);
  }
  return cap1([...pre, WORD[head] || head, ...post, num].filter(Boolean).join(' '));
}
function prettyParam(n) {                                 // (SEAT_T, REAR_FOOT_X, BEECH)
  const ts = String(n).toLowerCase().split('_').filter(Boolean);
  const out = ts.map((t, i) => i === ts.length - 1 && ts.length > 1 && DIM[t] ? DIM[t] : /^[xyz]\d*$/.test(t) ? t.toUpperCase() + ' position' : WORD[t] || t);
  return cap1(out.join(' '));
}
const sleep = ms => new Promise(r => setTimeout(r, ms));
async function api(path, body) {
  const r = await fetch(path, body === undefined ? {} : {
    method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Studio-Token': TOKEN }, body: JSON.stringify(body) });
  const t = await r.text();
  if (r.status === 403 && body !== undefined) { toast('The viewer was restarted: reloading the page...', 'bad'); setTimeout(() => location.reload(), 1200); }
  try { return JSON.parse(t); } catch { return { ok: false, error: t }; }
}
function toast(html, kind = '', ms = 4200) {
  const d = document.createElement('div'); d.className = kind; d.innerHTML = html;
  $('#toast').appendChild(d); setTimeout(() => d.remove(), ms);
}
const ago = t => { const s = Date.now() / 1000 - t; return s < 60 ? `${Math.max(0, s | 0)} s ago` : s < 3600 ? `${(s / 60) | 0} min ago` : new Date(t * 1000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }); };

// ------------------------------------------------------------------------------------------------ theme
const root = document.documentElement;
function setTheme(t) {
  root.dataset.theme = t; localStorage.setItem('studio-theme-v2', t);
  $('#btn-theme use').setAttribute('href', t === 'dark' ? '#i-sun' : '#i-moon');
  if (V.scene) { applySceneTheme(); need(); }
}
$('#btn-theme').onclick = () => setTheme(root.dataset.theme === 'dark' ? 'light' : 'dark');
$('#prog').onclick = async e => {
  e.stopPropagation();
  const box = $('#recent'); if (box.classList.contains('on')) { box.classList.remove('on'); return; }
  const r = await api('/api/recent');
  box.innerHTML = `<a class="rr" href="/gallery" style="text-decoration:none"><span class="rn">All designs</span><span class="ro">the gallery</span><span class="st">→</span></a>` + (r.recent || []).map(x => `<div class="rr ${x.this ? 'this' : ''}" data-out="${esc(x.out)}"><span class="rn">${esc(x.name)}</span>
    <span class="ro" title="${esc(x.out)}">${esc(x.out)}</span><span class="st">${x.versions} v</span></div>`).join('') || '';
  box.classList.add('on');
};
$('#recent').onclick = async e => {
  const r = e.target.closest('.rr'); if (!r || r.classList.contains('this') || !r.dataset.out) return;
  r.querySelector('.st').textContent = 'opening...';
  const o = await api('/api/open', { out: r.dataset.out });
  if (o.ok) location.href = o.url; else toast(esc(o.error), 'bad');
};
document.addEventListener('click', e => { if (!e.target.closest('#recent')) $('#recent').classList.remove('on'); });
$('#btn-help').onclick = () => $('#helpbox').classList.toggle('on');
$('#helpbox').onclick = e => { if (e.target.id === 'helpbox') $('#helpbox').classList.remove('on'); };
$('#btn-left').onclick = () => { $('#app').classList.toggle('no-left'); setTimeout(resize, 30); };

// ------------------------------------------------------------------------------------------------ 3D view
const V = { parts: new Map(), sets: new Map(), shown: null, needs: true };
const vp = $('#vp'), glc = $('#gl'), ink = $('#ink');
const renderer = new THREE.WebGLRenderer({ canvas: glc, antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.localClippingEnabled = true;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.shadowMap.autoUpdate = false;                  // (the light is fixed to the model: redraw the shadow only on change)
const shadowsChanged = () => { renderer.shadowMap.needsUpdate = true; };
const scene = new THREE.Scene(); V.scene = scene;
const camera = new THREE.PerspectiveCamera(35, 1, 0.5, 1e6);
camera.up.set(0, 0, 1); camera.position.set(400, -400, 300);
const controls = new OrbitControls(camera, glc);
controls.enableDamping = true; controls.dampingFactor = 0.12; controls.screenSpacePanning = true;
controls.zoomToCursor = true;
controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
controls.addEventListener('change', () => { need(); camMoved(); });
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
const hemi = new THREE.HemisphereLight(0xffffff, 0x445566, 0.45); hemi.position.set(0, 0, 1); scene.add(hemi);
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.6; sun.shadow.radius = 6;
scene.add(sun); scene.add(sun.target);
// a soft key light from the camera's side (above-left of it): the faces seen are lit, so light parts read against the
// floor in any view; no shadow (the sun keeps those)
const key = new THREE.DirectionalLight(0xffffff, 0.55); scene.add(key); scene.add(key.target);
const _kr = new THREE.Vector3(), _ku = new THREE.Vector3();
function placeKey() {
  const d = camera.position.clone().sub(controls.target), L = d.length();
  _kr.setFromMatrixColumn(camera.matrixWorld, 0); _ku.setFromMatrixColumn(camera.matrixWorld, 1);
  key.position.copy(camera.position).addScaledVector(_kr, -0.35 * L).addScaledVector(_ku, 0.45 * L); key.target.position.copy(controls.target);
}
const ground = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.ShadowMaterial({ opacity: 0.22 }));
ground.receiveShadow = true; scene.add(ground);
let grid = new THREE.Group(); scene.add(grid);
function makeGrid(size, div) {
  const dark = root.dataset.theme === 'dark';
  const g = new THREE.GridHelper(size, div, dark ? 0x3a4656 : 0xaab4c0, dark ? 0x232b36 : 0xd3d9e1);
  g.rotation.x = Math.PI / 2; g.material.transparent = true; g.material.opacity = dark ? 0.8 : 0.9; g.material.depthWrite = false;
  g.userData = grid.userData || {}; g.position.copy(grid.position); g.visible = grid.visible;
  grid.removeFromParent(); grid.geometry?.dispose(); scene.add(g); grid = g; return g;
}
const model = new THREE.Group(); scene.add(model);          // the shown version's parts (model mm, Z up)
const ghostG = new THREE.Group(); scene.add(ghostG);        // the before version, as an overlay
const overlay = new THREE.Group(); scene.add(overlay);      // measure lines, pins
const GLTF_TO_MODEL = new THREE.Matrix4().makeRotationX(Math.PI / 2).premultiply(new THREE.Matrix4().makeScale(1000, 1000, 1000));
const section = { on: false, axis: 'z', t: 0.5, flip: false, plane: new THREE.Plane(new THREE.Vector3(0, 0, -1), 0) };
const explode = { on: false, f: 0 };
let showEdges = true;
function applySceneTheme() {
  const dark = root.dataset.theme === 'dark';
  if (grid.userData.args) makeGrid(...grid.userData.args);
  ground.material.opacity = dark ? 0.35 : 0.16;
  for (const set of V.sets.values()) for (const p of set.parts.values()) if (p.edges) p.edges.material.color.set(edgeColor(p));
}
function need() { V.needs = true; }
let composerLift = 0;                                  // (px: half the composer's height while it is open)
function applyViewOffset() {
  const r = vp.getBoundingClientRect(), w = Math.max(1, r.width), h = Math.max(1, r.height);
  if (composerLift > 0) camera.setViewOffset(w, h, 0, composerLift, w, h); else camera.clearViewOffset();
  camera.updateProjectionMatrix(); need();
}
function resize() {
  const r = vp.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / Math.max(1, r.height); applyViewOffset();
  const pr = window.devicePixelRatio || 1;
  ink.width = Math.round(r.width * pr); ink.height = Math.round(r.height * pr);
  drawInk(); need();
}
window.addEventListener('resize', resize);
new ResizeObserver(resize).observe(vp);
function loop() {
  requestAnimationFrame(loop);
  const moving = controls.update();
  if (fly.active) stepFly();
  if (V.needs || moving || fly.active) { V.needs = false; placeKey(); renderer.render(scene, camera); drawAxes(); placeTags(); }
}

// ------------------------------------------------------------------------------------------------ loading a version's geometry
const loader = new GLTFLoader();
function loadGLB(url) { return new Promise((res, rej) => loader.load(url, g => res(g), undefined, rej)); }
function mergeScene(gltf) {
  gltf.scene.updateMatrixWorld(true);
  const geos = [], cols = [];
  gltf.scene.traverse(o => {
    if (!o.isMesh || !o.geometry?.attributes?.position) return;
    let g = o.geometry.clone();
    for (const k of Object.keys(g.attributes)) if (k !== 'position' && k !== 'normal') g.deleteAttribute(k);
    g.applyMatrix4(o.matrixWorld);
    geos.push(g); cols.push(o.material?.color || new THREE.Color(1, 1, 1));
  });
  if (new Set(cols.map(c => c.getHex())).size > 1)       // (a part in its own colours, as a catalogue board's real model: kept)
    geos.forEach((g, i) => { const n = g.attributes.position.count, a = new Float32Array(n * 3);
      for (let k = 0; k < n; k++) cols[i].toArray(a, k * 3); g.setAttribute('color', new THREE.BufferAttribute(a, 3)); });
  if (!geos.length) return null;
  const anyIdx = geos.some(g => g.index), allIdx = geos.every(g => g.index);
  const gs = anyIdx && !allIdx ? geos.map(g => g.index ? g.toNonIndexed() : g) : geos;
  for (const g of gs) if (!g.attributes.normal) g.computeVertexNormals();
  let m = gs.length === 1 ? gs[0] : mergeGeometries(gs, false);
  if (!m) return null;
  m.applyMatrix4(GLTF_TO_MODEL);
  m.computeBoundingBox(); m.computeBoundingSphere();
  return m;
}
// a clear material (MATERIALS: glass, clear acrylic / PC / PET...) is drawn see-through, so a bottle reads as glass
const CLEAR_RE = /glass|clear|transparent|acrylic|pmma|lexan|perspex|crystal/i;
function baseColor(p) { return p.mesh?.material.vertexColors ? '#ffffff' : p.meta.color || '#9aa3ad'; }   // (own colours: untinted)
function isClear(p) { return !!(p.material && CLEAR_RE.test(p.material) && !/fib(er|re)|filled|frosted|opaque|anodi[sz]|clear[ -]?coat|powder/i.test(p.material)); }
function partMaterial(p, geo) {
  const clear = isClear(p), own = !!geo?.attributes.color;
  const m = new THREE.MeshStandardMaterial({ color: new THREE.Color(own ? '#ffffff' : p.color || '#9aa3ad'), vertexColors: own, metalness: p.purchased ? 0.3 : 0.04,
    roughness: clear ? 0.08 : p.purchased ? 0.42 : 0.62, envMapIntensity: clear ? 1.4 : 0.85, clippingPlanes: [], side: THREE.FrontSide,
    polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
  if (clear) { m.transparent = true; m.opacity = 0.32; m.depthWrite = false; m.userData.clear = true; }
  if (p.placeholder) stripe(m);
  return m;
}
// a placeholder (PLACEHOLDER, or a catalogue part whose size is assumed): yellow diagonal bands in world space, 6 mm
// apart, so a stand-in never reads as the finished part; the checks still treat it as solid
function stripe(m) {
  m.userData.placeholder = true;
  m.customProgramCacheKey = () => 'placeholder';
  m.onBeforeCompile = sh => {
    sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vPhW;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvPhW = (modelMatrix * vec4(transformed, 1.0)).xyz;');
    sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vPhW;')
      .replace('#include <color_fragment>', '#include <color_fragment>\nif (fract((vPhW.x + vPhW.y + vPhW.z) / 6.0) < 0.5) diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.97, 0.76, 0.12), 0.85);');
  };
}
const loading = new Map();                             // (version -> its load in flight: one load each)
function loadSet(n, info, opts = {}) {
  const keep = opts.keep !== false;
  if (keep && V.sets.has(n)) return Promise.resolve(V.sets.get(n));
  if (keep && loading.has(n)) return loading.get(n);
  const pr = loadSetNow(n, info, { keep }).finally(() => loading.delete(n));
  if (keep) loading.set(n, pr);
  return pr;
}
async function loadSetNow(n, info, { keep = true } = {}) {
  const g = info.geom || { parts: [] };
  const set = { n, group: new THREE.Group(), parts: new Map(), bbox: new THREE.Box3(), info };
  const base = `/files/${info.dir}/`;
  const jobs = g.parts.filter(p => p.glb);
  let k = 0;
  // a part whose mesh signature did not change since a version already loaded reuses that mesh (no download, no
  // merge, its edges too): a one-part edit on a big assembly swaps in at once
  const known = new Map();
  for (const s of [...V.sets.values(), ...(motion.frames || []).filter(Boolean)]) for (const q of s.parts.values()) if (q.sha && !known.has(q.sha)) known.set(q.sha, q);
  let reused = 0;
  const work = async p => {
    try {
      const old = p.sha ? known.get(p.sha) : null;
      const url = base + encodeURIComponent(p.glb), early = p.early ? streamed.get(url) : null;   // (only one unchanged since)
      streamed.delete(url);
      const geo = old ? (pvGeo.get(old)?.orig || old.mesh.geometry) : early || mergeScene(await loadGLB(url));   // (never a preview's copy)
      if (!geo) return;
      if (old) { reused++; geo.userData.refs = (geo.userData.refs || 1) + 1; }
      const mat = partMaterial(p, geo);
      const mesh = new THREE.Mesh(geo, mat); mesh.castShadow = true; mesh.receiveShadow = false;   // (parts do not take their own shadow: no acne bands on curved faces; the ground does)
      mesh.userData.part = p.name;
      const cap = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: new THREE.Color(p.color || '#9aa3ad').multiplyScalar(0.55), side: THREE.BackSide, clippingPlanes: [] }));
      cap.visible = false; cap.userData.cap = true; cap.raycast = () => {};
      mesh.add(cap);
      const part = { name: p.name, mesh, cap, edges: null, meta: p, bbox: geo.boundingBox.clone(), sha: p.sha };
      if (old?.edges) {                                  // (the edges' geometry is shared too)
        const eg = old.edges.geometry; eg.userData.refs = (eg.userData.refs || 1) + 1;
        part.edges = new THREE.LineSegments(eg, old.edges.material.clone()); part.edges.raycast = () => {}; part.edges.visible = showEdges;
        part.edges.material.clippingPlanes = mat.clippingPlanes; mesh.add(part.edges);
      }
      set.parts.set(p.name, part);
      set.group.add(mesh);
      set.bbox.union(geo.boundingBox);
    } catch (e) { console.warn('part', p.name, e); }
    k++; $('#loading-txt').textContent = `Loading parts ${k} / ${jobs.length}`;
  };
  const q = jobs.slice(); const runners = [];
  for (let i = 0; i < Math.min(8, q.length); i++) runners.push((async () => { while (q.length) await work(q.shift()); })());
  await Promise.all(runners);
  set.reused = reused;
  const order = g.parts.map(p => p.name);              // (keep the program's part order)
  set.order = order.filter(nm => set.parts.has(nm));
  computeExplodeDirs(set, g.explode || {});
  if (keep) { V.sets.set(n, set); trimSets(n); }
  return set;
}
function trimSets(also) {
  const keep = new Set([V.shown, V.before, V.afterN, state.current, V.prevOfCurrent, also].filter(x => x != null));
  for (const [n, s] of V.sets) if (!keep.has(n) && V.sets.size > 4) { disposeSet(s); V.sets.delete(n); }
}
function disposeSet(s) {
  s.group.removeFromParent();
  const drop = g => { if (!g) return; g.userData.refs = (g.userData.refs || 1) - 1; if (g.userData.refs <= 0) g.dispose(); };
  for (const p of s.parts.values()) { drop(p.mesh.geometry); p.mesh.material.dispose(); p.cap.material.dispose(); if (p.edges) { drop(p.edges.geometry); p.edges.material.dispose(); } }
}
// CAD edges in Web Workers (EdgesGeometry on a 200k-triangle part takes seconds: never on the main thread)
const edgeWorkers = [], edgeJobs = new Map();
let edgeSeq = 0;
function edgeWorker(k) {
  if (!edgeWorkers[k]) {
    try {
      const w = new Worker('/assets/edges_worker.js', { type: 'module' });
      w.onmessage = e => { const j = edgeJobs.get(e.data.id); edgeJobs.delete(e.data.id); if (j) j(e.data); };
      edgeWorkers[k] = w;
    } catch { edgeWorkers[k] = null; }
  }
  return edgeWorkers[k];
}
// the outline colour: dark lines on a light part, light ones on a dark part (a black servo on the dark backdrop)
function isDarkPart(p) { const c = new THREE.Color(p.meta?.color || '#9aa3ad'); return 0.2126 * c.r + 0.7152 * c.g + 0.0722 * c.b < 0.06; }
function edgeColor(p) { const dark = root.dataset.theme === 'dark'; return isDarkPart(p) ? (dark ? 0x7d8794 : 0x5d6774) : (dark ? 0x05070a : 0x1c232c); }
function addEdges(p, positions) {
  if (p.edges || !positions) return;
  const dark = root.dataset.theme === 'dark';
  const eg = new THREE.BufferGeometry(); eg.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  const lm = new THREE.LineBasicMaterial({ color: edgeColor(p), transparent: true, opacity: isDarkPart(p) ? 0.5 : 0.38, clippingPlanes: p.mesh.material.clippingPlanes });
  p.edges = new THREE.LineSegments(eg, lm); p.edges.raycast = () => {}; p.edges.visible = showEdges && p.mesh.material.opacity >= 1;
  p.mesh.add(p.edges);
}
function buildEdges(set) {
  // small parts first: most of the edges show at once, the big shells follow
  const list = [...set.parts.values()].filter(p => !p.edges && p.mesh.geometry.attributes.position.count <= 3e6)
    .sort((a, b) => a.mesh.geometry.attributes.position.count - b.mesh.geometry.attributes.position.count);
  let pending = 0;
  list.forEach((p, i) => {
    const w = edgeWorker(i % 2), g = p.mesh.geometry;
    if (!w) { addEdges(p, new THREE.EdgesGeometry(g, 28).attributes.position.array); return; }
    const id = ++edgeSeq; pending++;
    edgeJobs.set(id, r => { pending--; if (!r.error) addEdges(p, r.edges); if (pending % 8 === 0 || !pending) { applyPartStates(); need(); } });
    const pos = g.attributes.position.array.slice(), idx = g.index ? g.index.array.slice() : null;
    w.postMessage({ id, position: pos, index: idx, angle: 28 }, idx ? [pos.buffer, idx.buffer] : [pos.buffer]);
  });
}
function computeExplodeDirs(set, declared) {
  const c = set.bbox.getCenter(new THREE.Vector3());
  const size = set.bbox.getSize(new THREE.Vector3()).length() || 1;
  for (const p of set.parts.values()) {
    if (declared[p.name]) { p.explode = new THREE.Vector3(...declared[p.name]); continue; }
    const pc = p.bbox.getCenter(new THREE.Vector3());
    const d = pc.sub(c);
    const len = d.length();
    p.explode = len < 1e-6 ? new THREE.Vector3(0, 0, 0) : d.multiplyScalar(0.6 * size / Math.max(len, 0.25 * size) * (0.4 + len / size));
  }
}
// a first open: each part as the build writes it (biggest first), faded in, so the design assembles on screen
// instead of appearing all at once when the last part is meshed; the finished version then takes over their meshes
const streamed = new Map();                              // (GLB url -> geometry, for loadSetNow to reuse)
const stream = { n: 'stream', group: new THREE.Group(), parts: new Map(), bbox: new THREE.Box3(), fitted: null };
async function onPartStreamed(ev) {
  if (V.shown != null || !ev.glb) return;               // (only while nothing is on screen yet)
  const url = `/files/${ev.dir}/${encodeURIComponent(ev.glb)}`;
  if (streamed.has(url) && !ev.replace) return;
  const was = stream.parts.get(ev.name);                // (a part the program changed after it was first shown)
  if (was) { was.mesh.removeFromParent(); stream.parts.delete(ev.name); }
  streamed.set(url, null);
  let geo;
  try { geo = mergeScene(await loadGLB(url)); } catch { streamed.delete(url); return; }
  if (!geo || V.shown != null) { streamed.delete(url); return; }
  streamed.set(url, geo);
  const mat = partMaterial(ev, geo), op = mat.opacity, tr = mat.transparent;
  const mesh = new THREE.Mesh(geo, mat); mesh.castShadow = true; mesh.userData.part = ev.name;
  stream.parts.set(ev.name, { name: ev.name, mesh, cap: null, edges: null, meta: ev, bbox: geo.boundingBox.clone() });
  stream.group.add(mesh); stream.bbox.union(geo.boundingBox);
  if (!model.children.includes(stream.group)) { model.clear(); model.add(stream.group); V.parts = stream.parts; $('#loading').style.display = 'none'; }
  const s = stream.bbox.getSize(new THREE.Vector3()).length();
  if (!stream.fitted || s > stream.fitted * 1.15) { const first = !stream.fitted; stream.fitted = s; placeStage(stream); fitView(!first); }
  mat.transparent = true; mat.opacity = 0;
  const t0 = performance.now();
  (function fade() { const k = Math.min(1, (performance.now() - t0) / 260); mat.opacity = op * k;
    if (k < 1) requestAnimationFrame(fade); else { mat.transparent = tr; mat.opacity = op; } need(); })();
  $('#stage-txt').textContent = ev.total ? `Building the model: ${stream.parts.size} of ${ev.total} parts` : `Building the model: ${stream.parts.size} parts so far`;
}
function showSet(set, { keepCamera = true } = {}) {
  const first = !V.shown && !V.sets.get(V.shown);
  model.clear();
  model.add(set.group);
  V.shown = set.n;
  V.parts = set.parts;
  applySection(); applyExplode(); applyFinishes(); renderPose(); renderFinishes(); updateJointsButton(); sendCard();
  if (!set.edgesBuilt) { set.edgesBuilt = true; buildEdges(set); }
  placeStage(set);
  if (first || !keepCamera) { if (!restoreCam()) fitView(false); }
  $('#loading').style.display = 'none';
  renderPartList(); updateChanged(); need();
}
function placeStage(set) {
  shadowsChanged();
  const b = set.bbox, s = b.getSize(new THREE.Vector3()), c = b.getCenter(new THREE.Vector3());
  const r = Math.max(s.x, s.y, s.z, 1);
  ground.position.set(c.x, c.y, b.min.z - 0.02 * r); ground.scale.set(r * 6, r * 6, 1);
  const cell = Math.pow(10, Math.floor(Math.log10(r / 3)));
  const n = Math.ceil(r * 3 / cell / 2) * 2;
  makeGrid(n * cell, n); grid.userData.args = [n * cell, n];
  grid.position.set(Math.round(c.x / cell) * cell, Math.round(c.y / cell) * cell, b.min.z - 0.02 * r + 0.001 * r);
  grid.userData.cell = cell;
  sun.position.set(c.x + r * 1.2, c.y - r * 1.6, c.z + r * 2.6); sun.target.position.copy(c);
  const sc = sun.shadow.camera; sc.left = -r * 1.4; sc.right = r * 1.4; sc.top = r * 1.4; sc.bottom = -r * 1.4; sc.near = 0.1; sc.far = r * 8; sc.updateProjectionMatrix();
  camera.near = Math.max(0.05, r / 2000); camera.far = r * 200; camera.updateProjectionMatrix();
}

// ------------------------------------------------------------------------------------------------ camera
const DIRS = { iso: [1, -1, 0.7], front: [0, -1, 0.1], right: [1, 0, 0.1], back: [0, 1, 0.1], left: [-1, 0, 0.1], top: [0, -0.05, 1] };
const fly = { active: false };
function visibleBox(names) {
  const b = new THREE.Box3();
  for (const p of V.parts.values()) if ((names ? names.includes(p.name) : p.mesh.visible)) b.union(partBox(p));
  return b.isEmpty() ? null : b;
}
function fitsFreeArea() {                               // (every corner of the visible model above the composer, on screen)
  const b = visibleBox(null); if (!b) return true;
  camera.updateMatrixWorld();
  const r = vp.getBoundingClientRect(), lo = -1 + 4 * composerLift / Math.max(1, r.height);
  for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) {
    const v = new THREE.Vector3(x, y, z).project(camera);
    if (v.x < -1 || v.x > 1 || v.y > 1 || v.y < lo) return false;
  }
  return true;
}
function fitView(animate = true, dir = null, names = null) {
  const b = visibleBox(names) || visibleBox(null);
  if (!b) return;
  const c = b.getCenter(new THREE.Vector3());
  const d = dir ? new THREE.Vector3(...dir).normalize() : camera.position.clone().sub(controls.target).normalize();
  const right = new THREE.Vector3().crossVectors(d.clone().negate(), camera.up);
  if (right.lengthSq() < 1e-9) right.set(1, 0, 0);
  right.normalize();
  const up = new THREE.Vector3().crossVectors(right, d.clone().negate()).normalize();
  const r = vp.getBoundingClientRect(), h = Math.max(1, r.height), free = Math.max(0.3, (h - 2 * composerLift) / h);
  const tV = Math.tan(camera.fov * Math.PI / 360) * free * 0.9, tH = Math.tan(camera.fov * Math.PI / 360) * camera.aspect * 0.9;
  let dist = 0;
  for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) {
    const v = new THREE.Vector3(x, y, z).sub(c);
    dist = Math.max(dist, v.dot(d) + Math.max(Math.abs(v.dot(right)) / tH, Math.abs(v.dot(up)) / tV));
  }
  flyTo(c.clone().add(d.multiplyScalar(Math.max(dist, camera.near * 4))), c, animate);
}
function flyTo(pos, target, animate = true) {
  if (!animate) { camera.position.copy(pos); controls.target.copy(target); controls.update(); need(); return; }
  Object.assign(fly, { active: true, t0: performance.now(), p0: camera.position.clone(), q0: controls.target.clone(), p1: pos.clone(), q1: target.clone() });
}
function stepFly() {
  const k = Math.min(1, (performance.now() - fly.t0) / 380), e = 1 - Math.pow(1 - k, 3);
  camera.position.lerpVectors(fly.p0, fly.p1, e); controls.target.lerpVectors(fly.q0, fly.q1, e);
  if (k >= 1) fly.active = false;
}
function camState() { return { position: camera.position.toArray(), target: controls.target.toArray(), up: camera.up.toArray(), fov: camera.fov }; }
function setCam(c) { camera.position.fromArray(c.position); controls.target.fromArray(c.target); controls.update(); need(); }
let camSaveT = 0;
function camMoved() {
  clearTimeout(camSaveT);
  camSaveT = setTimeout(() => { if (state.program) localStorage.setItem('studio-cam:' + state.program, JSON.stringify(camState())); }, 400);
  if (marks.length && marks.cam) inkVisible(camSame(marks.cam));
}
function restoreCam() {                                // (the last view of this design, when it still shows all of it:
  try {                                                 //  a camera left zoomed in, or a design that grew, is refitted
    const c = JSON.parse(localStorage.getItem('studio-cam:' + state.program)); if (!c?.position) return false;   //  from the same side)
    setCam(c); camera.updateMatrixWorld();
    const b = visibleBox(null); if (!b) return true;
    for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) {
      const q = new THREE.Vector3(x, y, z).project(camera);
      if (Math.abs(q.x) > 1.05 || Math.abs(q.y) > 1.05 || q.z > 1) { fitView(false); return true; }
    }
    return true;
  } catch {}
  return false;
}
$$('#viewbtns button').forEach(b => b.onclick = () => fitView(true, DIRS[b.dataset.v]));
$('#btn-fit').onclick = () => fitView(true);
// the small axes gizmo (top right)
const axc = $('#axes').getContext('2d');
function drawAxes() {
  const w = 144, c = 72; axc.clearRect(0, 0, w, w);
  const m = new THREE.Matrix4().extractRotation(camera.matrixWorldInverse);
  const ax = [['X', [1, 0, 0], '#ff5d5d'], ['Y', [0, 1, 0], '#3ecf8e'], ['Z', [0, 0, 1], '#5aa9ff']]
    .map(([l, v, col]) => { const p = new THREE.Vector3(...v).applyMatrix4(m); return { l, col, x: p.x, y: p.y, z: p.z }; }).sort((a, b) => a.z - b.z);
  for (const a of ax) {
    axc.strokeStyle = a.col; axc.lineWidth = 4; axc.globalAlpha = a.z < -0.2 ? 0.45 : 1;
    axc.beginPath(); axc.moveTo(c, c); axc.lineTo(c + a.x * 46, c - a.y * 46); axc.stroke();
    axc.fillStyle = a.col; axc.beginPath(); axc.arc(c + a.x * 52, c - a.y * 52, 11, 0, 7); axc.fill();
    axc.fillStyle = '#fff'; axc.font = '600 13px IBM Plex Sans, sans-serif'; axc.textAlign = 'center'; axc.textBaseline = 'middle';
    axc.fillText(a.l, c + a.x * 52, c - a.y * 52 + 1);
  }
  axc.globalAlpha = 1;
}

// ------------------------------------------------------------------------------------------------ part states: visibility, selection, highlight
const P = { hidden: new Set(), sel: new Set(), hl: null, isolate: null };
const HL_COLORS = ['#ff7a3d', '#4da3ff', '#3ecf8e', '#c77dff', '#ffd60a', '#ff5d8f', '#2ad4d4', '#a3e635'];
function hlColor(name) { const i = (P.hl || []).indexOf(name); return i < 0 ? null : HL_COLORS[i % HL_COLORS.length]; }
function applyPartStates() {
  shadowsChanged();
  const dim = P.hl && P.hl.length ? new Set(P.hl) : (P.isolate ? null : null);
  for (const p of V.parts.values()) {
    const vis = !P.hidden.has(p.name) && (!P.isolate || P.isolate.has(p.name));
    p.mesh.visible = vis;
    const m = p.mesh.material;
    const isSel = P.sel.has(p.name), isHl = dim && dim.has(p.name), faded = dim && !dim.has(p.name);
    const hc = isHl && P.hl.length > 1 ? hlColor(p.name) : null;           // (several parts: one colour each)
    m.color.set(faded ? '#8a96a3' : hc || baseColor(p));
    if (isSel) m.emissive.copy(m.color); else m.emissive.set(0x000000);    // (selected: brighter, same hue)
    m.emissiveIntensity = isSel ? 0.35 : 0;
    const clear = !!m.userData.clear, full = clear ? 0.32 : 1;   // (a clear part stays see-through)
    const op = faded ? Math.min(0.16, full) : full;
    m.transparent = op < 1; m.opacity = op; m.depthWrite = op >= 1;
    p.mesh.castShadow = op >= 1;
    if (p.edges) {                                       // (a highlighted part keeps its colour; its edges turn accent)
      p.edges.visible = (showEdges || isHl || isSel) && (op >= 1 || (clear && !faded));
      p.edges.material.color.set(isSel ? 0x4da3ff : isHl ? (root.dataset.theme === 'dark' ? 0xffffff : 0x111111) : edgeColor(p));
      p.edges.material.opacity = isHl || isSel ? 0.95 : isDarkPart(p) ? 0.5 : 0.38;
    }
    m.needsUpdate = true;
  }
  $$('#plist .prow').forEach(r => {
    const nm = r.dataset.n;
    r.classList.toggle('sel', P.sel.has(nm)); r.classList.toggle('hidden', P.hidden.has(nm) || (P.isolate && !P.isolate.has(nm)));
    r.classList.toggle('hl', !!(dim && dim.has(nm)));
    const sw = r.querySelector('.sw'), pp = V.parts.get(nm);
    if (sw && pp) sw.style.background = (dim && dim.size > 1 && hlColor(nm)) || pp.meta.color || '#9aa3ad';
    r.querySelector('.eye use')?.setAttribute('href', P.hidden.has(nm) ? '#i-eyeoff' : '#i-eye');
  });
  $$('#plist details.pg').forEach(d => {                 // (a group's header: all hidden / the group isolated)
    const ns = groupNames(d), sm = d.querySelector(':scope > summary');
    const hid = ns.length && ns.every(n => P.hidden.has(n)), iso = !!P.isolate && ns.length === P.isolate.size && ns.every(n => P.isolate.has(n));
    sm.querySelector('.eye use')?.setAttribute('href', hid ? '#i-eyeoff' : '#i-eye');
    sm.classList.toggle('hid', !!hid); sm.classList.toggle('isod', iso);
  });
  updateComposer(); need();
}
function select(name, add = false) {
  if (!add) P.sel.clear();
  if (name) { if (add && P.sel.has(name)) P.sel.delete(name); else P.sel.add(name); }
  applyPartStates(); showSelInfo();
  if (name) {                                            // (its row: the folded groups around it opened, scrolled to)
    const r = $(`#plist .prow[data-n="${CSS.escape(name)}"]`);
    if (r) { for (let d = r.closest('details'); d; d = d.parentElement?.closest('details')) d.open = true; r.scrollIntoView({ block: 'nearest' }); }
  }
}
let spotBox = null;
function highlight(names, fly = true) {
  P.hl = names && names.length ? names : null;
  applyPartStates();
  if (spotBox) { spotBox.removeFromParent(); spotBox.geometry.dispose(); spotBox = null; }
  // two parts named (an overlap, a near miss, a part resting on another): where their boxes meet is the spot
  if (P.hl && P.hl.length === 2 && P.hl.every(n => V.parts.has(n))) {
    const [a, b] = P.hl.map(n => partBox(V.parts.get(n)));
    const s = a.clone().intersect(b);
    if (!s.isEmpty()) {
      const pad = Math.max(1, 0.06 * a.clone().union(b).getSize(new THREE.Vector3()).length());
      s.expandByScalar(pad);
      spotBox = new THREE.Box3Helper(s, 0xb9852c); spotBox.material.depthTest = false; spotBox.material.transparent = true; spotBox.renderOrder = 9;
      overlay.add(spotBox); need();
      if (fly) {
        const sph = s.getBoundingSphere(new THREE.Sphere()), u = a.clone().union(b).getBoundingSphere(new THREE.Sphere());
        const r = Math.max(sph.radius * 2.5, u.radius * 0.6), d = camera.position.clone().sub(controls.target).normalize();
        const fov = camera.fov * Math.PI / 180;
        flyTo(sph.center.clone().add(d.multiplyScalar(r / Math.sin(Math.min(fov, fov * camera.aspect) / 2))), sph.center);
        return;
      }
    }
  }
  if (P.hl && fly) fitView(true, null, P.hl);
}
$('#btn-showall').onclick = () => { P.hidden.clear(); P.isolate = null; P.hl = null; $$('.find.on').forEach(f => f.classList.remove('on')); applyPartStates(); };
$('#btn-clearsel').onclick = () => select(null);

// a long parts list in groups: by a location token the names share (thigh_fl, servo_hip_fl -> "fl"; _l / _r), else by
// the first word when two or more share it; each group's bought parts folded under it. Short lists and searches stay flat.
const pgOpen = new Map();                                // group key -> open (kept across re-renders)
function partGroups(names, set) {
  const tok = n => n.toLowerCase().split('_').filter(t => t && !/^\d+$/.test(t));
  const cnt = new Map();
  for (const n of names) for (const t of new Set(tok(n).slice(1))) cnt.set(t, (cnt.get(t) || 0) + 1);
  // (a location: a side or a corner, fl / fr / l / r / left / rear..., not a feature word like base or elbow)
  const SIDE = /^([lrfbudio]{1,2}|left|right|front|rear|back|top|bottom|upper|lower|inner|outer|port|stbd|starboard)$/;
  const loc = new Set([...cnt].filter(([t, c]) => c >= Math.max(3, names.length * 0.1) && SIDE.test(t)).map(([t]) => t));
  let key;
  if (loc.size >= 2) key = n => { const ts = tok(n).slice(1).filter(t => loc.has(t)); return ts.length ? ts[ts.length - 1] : ''; };
  else {
    const first = new Map(); for (const n of names) { const f = tok(n)[0] || n; first.set(f, (first.get(f) || 0) + 1); }
    key = n => { const f = tok(n)[0] || n; return first.get(f) > 1 ? f : ''; };
  }
  const groups = new Map();
  for (const n of names) { const k = key(n); if (!groups.has(k)) groups.set(k, []); groups.get(k).push(n); }
  let other = groups.get(''); groups.delete('');
  if (other && other.length > 24 && loc.size >= 2) {      // (a big remainder: by its first word too)
    const first = new Map(); for (const n of other) { const f = tok(n)[0] || n; first.set(f, (first.get(f) || 0) + 1); }
    const rest = [];
    for (const n of other) { const f = tok(n)[0] || n; if (first.get(f) > 1 && !loc.has(f)) { if (!groups.has(f)) groups.set(f, []); groups.get(f).push(n); } else rest.push(n); }
    other = rest;
  }
  if (other && other.length) groups.set('', other);       // (the ungrouped last)
  return groups;
}
function partRow(set, n) {
  const p = set.parts.get(n), m = p.meta;
  return `<div class="prow" data-n="${esc(n)}"><span class="sw" style="background:${esc(m.color || '#9aa3ad')}"></span>
      <span class="nm" title="${esc(pretty(n))}">${esc(pretty(n))}</span>${p.changed ? '<span class="chg" title="changed since the version before"></span>' : ''}
      ${m.purchased ? '<span class="tag">bought</span>' : m.material ? `<span class="tag mat" title="${esc(m.material)}${m.process ? ' · ' + esc(PROCESS_NAMES[m.process] || m.process) : ''}">${esc(m.material.split(/[,(;]/)[0].trim())}</span>` : ''}
      <span class="act"><button class="iso" title="Isolate"><svg><use href="#i-target"/></svg></button>
      <button class="eye" title="Hide / show"><svg><use href="#i-eye"/></svg></button></span></div>`;
}
function renderPartList() {
  const q = $('#psearch').value.trim().toLowerCase();
  const set = V.sets.get(V.shown);
  const names = set ? set.order : [];
  $('#pcount').textContent = names.length ? names.length : '';
  let html;
  if (q || names.length <= 24) html = names.filter(n => !q || n.toLowerCase().includes(q)).map(n => partRow(set, n)).join('');
  else {
    const groups = partGroups(names, set), many = groups.size > 1;
    html = [...groups].map(([g, list]) => {
      const made = list.filter(n => !set.parts.get(n).meta.purchased), bought = list.filter(n => set.parts.get(n).meta.purchased);
      const bk = 'b:' + g, open = pgOpen.get(g) ?? names.length <= 40, bopen = pgOpen.get(bk) ?? false;   // (a long list: its groups start folded)
      const boughtHtml = bought.length && !made.length ? bought.map(n => partRow(set, n)).join('') : bought.length ? `<details class="pgb" data-g="${esc(bk)}"${bopen ? ' open' : ''}><summary>${bought.length} bought</summary>${bought.map(n => partRow(set, n)).join('')}</details>` : '';
      if (!many) return made.map(n => partRow(set, n)).join('') + boughtHtml;
      const label = !g ? 'Other' : SIDE[g] ? cap1(SIDE[g]) : (t => /s$/.test(t) ? t : t + 's')(pretty(g));
      return `<details class="pg" data-g="${esc(g)}"${open ? ' open' : ''}><summary><span class="pgn">${esc(label)}</span><span class="pgc">${list.length}</span>
        <span class="act"><button class="iso" title="Isolate the group"><svg><use href="#i-target"/></svg></button><button class="eye" title="Hide / show the group"><svg><use href="#i-eye"/></svg></button></span></summary>
        ${made.map(n => partRow(set, n)).join('')}${boughtHtml}</details>`;
    }).join('');
  }
  $('#plist').innerHTML = html || `<div class="empty">${set ? 'No part matches.' : 'No geometry yet.'}</div>`;
  applyPartStates();
}
$('#plist').addEventListener('toggle', e => { const d = e.target; if (d.dataset?.g != null) pgOpen.set(d.dataset.g, d.open); }, true);
function groupNames(d) { return $$('.prow', d).map(r => r.dataset.n); }
$('#psearch').oninput = renderPartList;
$('#plist').onclick = e => {
  const gh = e.target.closest('summary'), gd = gh?.parentElement;
  if (gh && gd?.classList.contains('pg') && e.target.closest('.act')) {      // (a group's eye / isolate)
    e.preventDefault();
    const ns = groupNames(gd);
    if (e.target.closest('.eye')) { const all = ns.every(n => P.hidden.has(n)); for (const n of ns) all ? P.hidden.delete(n) : P.hidden.add(n); applyPartStates(); }
    else if (e.target.closest('.iso')) { const same = P.isolate && P.isolate.size === ns.length && ns.every(n => P.isolate.has(n)); P.isolate = same ? null : new Set(ns); applyPartStates(); fitView(true, null, P.isolate ? ns : null); }
    return;
  }
  const row = e.target.closest('.prow'); if (!row) return;
  const n = row.dataset.n;
  if (e.target.closest('.eye')) { P.hidden.has(n) ? P.hidden.delete(n) : P.hidden.add(n); applyPartStates(); return; }
  if (e.target.closest('.iso')) { P.isolate = P.isolate && P.isolate.size === 1 && P.isolate.has(n) ? null : new Set([n]); applyPartStates(); fitView(true, null, P.isolate ? [n] : null); return; }
  select(n, e.shiftKey || e.metaKey || e.ctrlKey);
};
$('#plist').ondblclick = e => { const row = e.target.closest('.prow'); if (row) fitView(true, null, [row.dataset.n]); };
function pulseChanged() {                              // (a new version: its changed parts flash twice)
  const set = V.sets.get(V.shown); if (!set) return;
  const ch = [...set.parts.values()].filter(p => p.changed && p.mesh.visible); if (!ch.length || ch.length === set.parts.size) return;
  const t0 = performance.now(), T = 1800;               // (a glow that fades: the parts the change touched)
  const step = () => {
    const k = Math.min(1, (performance.now() - t0) / T), a = k < 0.15 ? k / 0.15 : 1 - (k - 0.15) / 0.85;
    for (const p of ch) { if (!p.mesh.parent) continue; p.mesh.material.emissive.set(0x4da3ff); p.mesh.material.emissiveIntensity = 0.75 * Math.max(0, a); }
    need();
    if (k < 1) requestAnimationFrame(step); else applyPartStates();
  };
  requestAnimationFrame(step);
}
function updateChanged() {
  const set = V.sets.get(V.shown); if (!set) return;
  const prev = V.sets.get(prevVersionOf(set.n));
  let k = 0;
  for (const p of set.parts.values()) {
    const q = prev?.parts.get(p.name);
    p.changed = !!prev && (!q || (p.sha && q.sha ? p.sha !== q.sha : false));
    if (p.changed) k++;
  }
  $('#pchanged').textContent = prev && k ? `${k} changed` : '';
  $$('#plist .prow').forEach(r => { const p = set.parts.get(r.dataset.n); const has = r.querySelector('.chg'); if (p?.changed && !has) r.querySelector('.nm').insertAdjacentHTML('afterend', '<span class="chg" title="changed since the version before"></span>'); });
}

// ------------------------------------------------------------------------------------------------ picking (raycast) and hover
const ray = new THREE.Raycaster();
function ndc(x, y) { const r = glc.getBoundingClientRect(); return new THREE.Vector2(((x - r.left) / r.width) * 2 - 1, -((y - r.top) / r.height) * 2 + 1); }
function pick(x, y) {
  ray.setFromCamera(ndc(x, y), camera);
  const meshes = [...V.parts.values()].filter(p => p.mesh.visible && (p.mesh.material.opacity >= 1 ||   // (faded parts let the
    (p.mesh.material.userData.clear && p.mesh.material.opacity >= 0.32))).map(p => p.mesh);          //  click through; a clear one is picked)
  const hits = ray.intersectObjects(meshes, false);
  for (const h of hits) {
    if (section.on && section.plane.distanceToPoint(h.point) < 0) continue;
    const p = V.parts.get(h.object.userData.part);
    const local = h.object.worldToLocal(h.point.clone());   // (model coordinates, as built: explode and pose taken off)
    const n = h.face ? h.face.normal.clone().normalize() : null;
    return { part: p.name, point: local, world: h.point.clone(), normal: n };
  }
  return null;
}
let downAt = null;
glc.addEventListener('pointerdown', e => { downAt = [e.clientX, e.clientY, performance.now()]; });
glc.addEventListener('pointerup', e => {
  if (!downAt) return;
  const moved = Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]);
  downAt = null;
  if (moved > 4 || e.button !== 0) return;
  const h = pick(e.clientX, e.clientY);
  if (mode === 'measure') return measureClick(h);
  if (mode === 'pin') return h ? addPin(h) : toast('Pin a note ON a part.');
  select(h ? h.part : null, e.shiftKey || e.metaKey || e.ctrlKey);
});
glc.addEventListener('dblclick', e => { const h = pick(e.clientX, e.clientY); if (h) flyTo(camera.position.clone().sub(controls.target).add(h.world), h.world); });
let hoverT = 0;
glc.addEventListener('pointermove', e => {
  if (e.buttons) { $('#hover').style.display = 'none'; return; }
  cancelAnimationFrame(hoverT);
  hoverT = requestAnimationFrame(() => {
    const h = pick(e.clientX, e.clientY), tip = $('#hover');
    if (!h) { tip.style.display = 'none'; return; }
    const r = vp.getBoundingClientRect();
    tip.style.display = 'block'; tip.style.left = (e.clientX - r.left) + 'px'; tip.style.top = (e.clientY - r.top) + 'px';
    tip.textContent = mode === 'measure' || mode === 'pin' ? `${h.part}  (${h.point.toArray().map(v => v.toFixed(1)).join(', ')})` : h.part;
  });
});
glc.addEventListener('pointerleave', () => { $('#hover').style.display = 'none'; });

function meshVolume(g) {
  const pos = g.attributes.position.array, idx = g.index ? g.index.array : null, n = idx ? idx.length : pos.length / 3;
  let v = 0;
  for (let i = 0; i < n; i += 3) {
    const a = (idx ? idx[i] : i) * 3, b = (idx ? idx[i + 1] : i + 1) * 3, c = (idx ? idx[i + 2] : i + 2) * 3;
    v += pos[a] * (pos[b + 1] * pos[c + 2] - pos[b + 2] * pos[c + 1]) - pos[a + 1] * (pos[b] * pos[c + 2] - pos[b + 2] * pos[c])
      + pos[a + 2] * (pos[b] * pos[c + 1] - pos[b + 1] * pos[c]);
  }
  return Math.abs(v / 6);
}
const safeName = n => String(n).replace(/[^a-zA-Z0-9_-]+/g, '_').replace(/^_+|_+$/g, '') || 'part';   // (occ_runner._safe_name)
// a program's PROCESS values (fab_pack, ai_prompts_v2), as the card names them; anything else shows as declared
const PROCESS_NAMES = { print: '3D printing', sheet: 'cut from sheet', laser: 'laser cut', waterjet: 'waterjet cut',
  cnc2: 'CNC, 2-axis (flat)', cnc3: 'CNC machined', cast: 'cast', turned: 'turned on a lathe', wood: 'woodwork' };
function renderInspector() {
  const el = $('#insp');
  if (P.sel.size !== 1 || mode !== 'orbit') { el.classList.remove('on'); return; }
  const name = [...P.sel][0], p = V.parts.get(name); if (!p) { el.classList.remove('on'); return; }
  const s = p.bbox.getSize(new THREE.Vector3()), summ = currentInfo()?.summary;
  const row = (summ?.parts || []).find(x => x.name === name) || {};
  if (p.volume == null) p.volume = meshVolume(p.mesh.geometry);
  const re = partNameRegex(), finds = [...(summ?.feedback || []).map(t => [t, '']), ...(summ?.advisory || []).map(t => [String(t), 'adv'])]
    .filter(([t]) => partsIn(t, re).includes(name));
  el.innerHTML = `<div class="ih"><span class="sw" style="background:${esc(p.meta.color || '#9aa3ad')}"></span><b title="${esc(pretty(name))}">${esc(pretty(name))}</b>
    <span class="tag">${p.meta.purchased ? 'bought' : 'designed'}</span>${p.meta.placeholder ? '<span class="pill" style="color:#8a5f19;background:#fbf4e4">placeholder</span>' : ''}${p.changed ? '<span class="pill" style="color:var(--info)">changed</span>' : ''}</div>
    <div class="kv">${p.meta.purchased ? '' : `<div>made by</div><div>${esc(PROCESS_NAMES[p.meta.process] || p.meta.process || (/alumin|steel|brass|bronze|copper|titan|6061|7075/i.test(p.meta.material || '') ? 'not declared' : '3D printing'))}</div>`}
    ${p.meta.material ? `<div>material</div><div>${esc(p.meta.material)}</div>` : ''}${p.meta.placeholder ? `<div>placeholder</div><div>${esc(p.meta.placeholder)}</div>` : ''}${p.meta.reference ? `<div>like</div><div>${p.meta.reference.url ? `<a href="${esc(p.meta.reference.url)}" target="_blank" rel="noopener noreferrer">${esc(p.meta.reference.like)}</a>` : esc(p.meta.reference.like) + ' <span style="color:var(--fg3)">(no source)</span>'}</div>` : ''}<div>size</div><div>${fmt(s.x)} × ${fmt(s.y)} × ${fmt(s.z)} mm</div><div>volume</div><div>${fmt(p.volume / 1000, 2)} cm³</div>
    ${row.solids != null ? `<div>solids</div><div>${row.solids}</div>` : ''}${row.seams ? `<div>seam lines</div><div>${row.seams}</div>` : ''}</div>
    ${finds.length ? `<div class="sec" style="margin:4px 0">Named in ${finds.length} finding${finds.length > 1 ? 's' : ''}</div>` + finds.slice(0, 3).map(([t, c], i) =>
      `<div class="if" data-fi="${i}" style="${c ? 'border-left-color:var(--warn)' : ''}">${esc(t.length > 110 ? t.slice(0, 110) + '...' : t)}</div>`).join('') : '<div class="help">No finding names this part.</div>'}
    ${(() => { const mv = paramMoves(); if (!mv) return ''; const by = Object.entries(mv).filter(([, ps]) => ps.includes(name)).map(([k]) => k);
      return by.length ? `<div class="sec" style="margin:6px 0 4px">Moved by ${by.length} parameter${by.length > 1 ? 's' : ''}</div><div class="ps">${by.slice(0, 12).map(k => `<span class="pill pjump" data-p="${esc(k)}" style="cursor:pointer">${esc(k)}</span>`).join('')}</div>` : ''; })()}
    <div class="ib"><button class="btn sm" data-a="iso">Isolate</button><button class="btn sm" data-a="hide">Hide</button><button class="btn sm" data-a="fit">Fit</button>
    <button class="btn sm primary" data-a="comment">Comment on it</button></div>
    ${summ ? `<div class="ib"><a class="btn sm ghost" download href="/files/${esc(currentInfo().dir)}/checks/${encodeURIComponent(safeName(name))}.step">STEP of the part</a>
      <a class="btn sm ghost" download href="/files/${esc(currentInfo().dir)}/checks/model.step">STEP of the model</a>${(summ.solidcraft || []).map(d =>
        `<a class="btn sm ghost" download href="/files/${esc(currentInfo().dir)}/checks/${esc(d.file)}" title="The SolidCraft design these parts came from: open it in SolidCraft and edit it with its history; a save rebuilds this view">SolidCraft design</a>`).join('')}</div>` : ''}`;
  el.dataset.part = name; el.classList.add('on');
}
$('#insp').onclick = e => {
  const name = $('#insp').dataset.part, a = e.target.closest('[data-a]')?.dataset.a, f = e.target.closest('.if');
  const pj = e.target.closest('.pjump');
  if (pj) { openTab('params'); const row = $(`#param-box .param[data-n="${CSS.escape(pj.dataset.p)}"]`); if (row) { row.scrollIntoView({ block: 'center' }); row.classList.add('flash'); setTimeout(() => row.classList.remove('flash'), 1200); } return; }
  if (f) { openTab('find'); const card = [...$$('#p-find .find')].find(c => JSON.parse(c.dataset.parts || '[]').includes(name) && c.textContent.includes(f.textContent.replace(/\.\.\.$/, '').slice(0, 60))); if (card) { card.scrollIntoView({ block: 'center' }); card.click(); } return; }
  if (a === 'iso') { P.isolate = new Set([name]); applyPartStates(); fitView(true, null, [name]); }
  else if (a === 'hide') { P.hidden.add(name); P.sel.delete(name); applyPartStates(); renderInspector(); }
  else if (a === 'fit') fitView(true, null, [name]);
  else if (a === 'comment') { composerAsked = true; updateComposer(); $('#fb-text').focus(); }
};
function showSelInfo() {
  const hud = $('#hud');
  renderInspector();
  if (!P.sel.size) { hudDefault(); return; }
  const names = [...P.sel];
  const b = visibleBox(names) || new THREE.Box3();
  const s = b.getSize(new THREE.Vector3());
  const summ = currentInfo()?.summary;
  const mp = summ?.mass?.parts || summ?.mass?.per_part;
  const g = names.length === 1 && mp ? (Array.isArray(mp) ? mp.find(x => x.name === names[0])?.mass_g : mp[names[0]]?.mass_g ?? mp[names[0]]) : null;
  const m = names.length === 1 ? V.sets.get(V.shown)?.parts.get(names[0])?.meta : null;   // (the title block, for the selection)
  hud.innerHTML = `<div class="tb-k">${names.length === 1 ? 'Part' : 'Selection'}</div><div class="tb-v tb-name">${esc(names.length === 1 ? pretty(names[0]) : names.length + ' parts')}</div>
    ${m ? `<div class="tb-k">Made</div><div class="tb-v">${m.purchased ? 'bought' : esc(PROCESS_NAMES[m.process] || m.process || (/alumin|steel|brass|bronze|copper|titan|6061|7075/i.test(m.material || '') ? 'not declared' : '3D printing'))}${m.material ? ` <span class="tb-dim">· ${esc(m.material)}</span>` : ''}</div>` : ''}
    <div class="tb-k">Envelope</div><div class="tb-v">${fmt(s.x)} × ${fmt(s.y)} × ${fmt(s.z)} mm</div>
    ${g != null && typeof g === 'number' ? `<div class="tb-k">Mass</div><div class="tb-v">${fmt(g)} g</div>` : ''}`;
}
function hudDefault() {
  const set = V.sets.get(V.shown);
  if (!set) { $('#hud').innerHTML = ''; return; }
  const s = set.bbox.getSize(new THREE.Vector3());
  let tri = 0; for (const p of set.parts.values()) tri += (p.mesh.geometry.index ? p.mesh.geometry.index.count : p.mesh.geometry.attributes.position.count) / 3;
  const made = [...set.parts.values()].filter(p => !p.meta.purchased).length, info = currentInfo(), nf = info?.summary?.feedback?.length;
  const st = !info?.summary ? ['—', ''] : info.summary.ok === false ? ['DID NOT BUILD', 'bad'] : nf ? [`${nf} TO FIX`, 'bad'] : ['ALL PASSED', 'ok'];
  $('#hud').innerHTML = `<div class="tb-k">Design</div><div class="tb-v tb-name">${esc(state.title || '')}</div>
    <div class="tb-k">Version</div><div class="tb-v">${V.shown == null ? '-' : vname(V.shown).replace('Version ', '')}</div>
    <div class="tb-k">Envelope</div><div class="tb-v">${fmt(s.x)} × ${fmt(s.y)} × ${fmt(s.z)} mm</div>
    <div class="tb-k">Parts</div><div class="tb-v">${set.parts.size} <span class="tb-dim">· ${made} made · ${set.parts.size - made} bought</span></div>
    <div class="tb-k">Checks</div><div class="tb-v tb-st ${st[1]}">${st[0]}</div>`;
}

// ------------------------------------------------------------------------------------------------ section, explode, edges
function applySection() {
  shadowsChanged();
  const set = V.sets.get(V.shown);
  const onScreen = new Set(model.children);
  for (const s of [...V.sets.values(), ...(motion.frames || []).filter(Boolean)]) for (const p of s.parts.values()) {
    const shown = onScreen.has(s.group);
    const cl = section.on && shown ? [section.plane] : [];
    p.mesh.material.clippingPlanes = cl; p.cap.material.clippingPlanes = cl; p.cap.visible = section.on && shown;
    if (p.edges) p.edges.material.clippingPlanes = cl;
    p.mesh.material.needsUpdate = true; p.cap.material.needsUpdate = true;
  }
  if (!set) return;
  const b = set.bbox, ax = section.axis;
  const lo = b.min[ax], hi = b.max[ax], v = lo + (hi - lo) * section.t;
  const n = new THREE.Vector3(ax === 'x' ? 1 : 0, ax === 'y' ? 1 : 0, ax === 'z' ? 1 : 0).multiplyScalar(section.flip ? 1 : -1);
  section.plane.normal.copy(n); section.plane.constant = section.flip ? -v : v;
  $('#sec-val').textContent = `${ax.toUpperCase()} ${v.toFixed(1)}`;
  need();
}
$('#btn-section').onclick = () => { section.on = !section.on; $('#btn-section').classList.toggle('on', section.on); $('#sub-section').classList.toggle('on', section.on); closeOtherSubs('sub-section'); applySection(); };
$('#sec-pos').oninput = e => { section.t = e.target.value / 1000; applySection(); };
$$('#sec-axis button').forEach(b => b.onclick = () => { section.axis = b.dataset.a; $$('#sec-axis button').forEach(x => x.classList.toggle('on', x === b)); applySection(); });
$('#sec-flip').onclick = () => { section.flip = !section.flip; applySection(); };
function applyExplode() {
  applyTransforms();
  need(); placeTags();
}
$('#btn-explode').onclick = () => { explode.on = !explode.on; $('#btn-explode').classList.toggle('on', explode.on); $('#sub-explode').classList.toggle('on', explode.on); closeOtherSubs('sub-explode');
  if (explode.on && explode.f === 0) { explode.f = 0.5; $('#exp-f').value = 500; $('#exp-val').textContent = '50 %'; } applyExplode(); };
$('#exp-f').oninput = e => { explode.f = e.target.value / 1000; $('#exp-val').textContent = `${Math.round(explode.f * 100)} %`; applyExplode(); };
$('#btn-edges').classList.add('on');
// ------------------------------------------------------------------------------------------------ pose: the JOINTS, in the browser
// Each joint moves its parts (part + carry) about its axis (or along it, a slide), coupled parts in proportion. A part
// moved by several joints (a chain) takes them outermost first: the joint that carries more parts is the parent.
const pose = {};                                        // joint label -> degrees (or mm for a slide)
function jointsDecl() { const s = V.sets.get(V.afterN ?? V.shown); return (s?.info?.geom?.joints || []).filter(j => !j.error); }
function jMatrix(kind, point, dir, u) {
  if (kind === 'slide') return new THREE.Matrix4().makeTranslation(dir[0] * u, dir[1] * u, dir[2] * u);
  const p = new THREE.Vector3(...point), d = new THREE.Vector3(...dir).normalize();
  return new THREE.Matrix4().makeTranslation(p.x, p.y, p.z).multiply(new THREE.Matrix4().makeRotationAxis(d, u * Math.PI / 180))
    .multiply(new THREE.Matrix4().makeTranslation(-p.x, -p.y, -p.z));
}
function poseMatrices(skip = null) {                   // (skip: a joint left out: where that joint's own frame has moved to)
  const per = new Map();                                // part -> [[size, matrix], ...]
  for (const j of jointsDecl()) {
    const u = pose[j.label] || 0; if (!u || j.label === skip) continue;
    const movers = [...j.parts, ...j.carry], size = movers.length;
    const add = (names, M) => { for (const n of names) { if (!per.has(n)) per.set(n, []); per.get(n).push([size, M]); } };
    add(movers, jMatrix(j.type, j.point, j.direction, u));
    for (const c of j.coupled || []) add(c.parts, c.slide ? new THREE.Matrix4().makeTranslation(c.slide[0] * u, c.slide[1] * u, c.slide[2] * u) : jMatrix('revolute', c.point, c.direction, (c.rotate || 1) * u));
  }
  const out = new Map();
  for (const [n, list] of per) { list.sort((a, b) => b[0] - a[0]); const M = new THREE.Matrix4(); for (const [, m] of list) M.multiply(m); out.set(n, M); }
  return out;
}
function partBox(p) { return p.bbox.clone().applyMatrix4(p.mesh.matrix); }
// slider preview: while a parameter's new value builds, the parts it moves are moved at once by the measured map (the
// probe nudged each parameter and kept every moved part's box): each part's box shifted / stretched per axis by the
// change, linear in the value. Exact for parts that only translate; a stretch or a turn is approximate. The built
// geometry replaces it when it lands (a new version shown).
const pv = { A: new Map(), on: false, target: new Map() };   // (target: the values dragged to, until built)
function probeInfo() {                                   // (the shown version's map, else the newest that has one)
  const c = currentInfo(); if (c?.param_parts?.boxes) return c.param_parts;
  let best = null; for (const [n, i] of infoCache) if (i?.param_parts?.boxes && (!best || n > best[0])) best = [n, i.param_parts];
  return best && best[1];
}
// a stretched part: its ends kept rigid (the low quarter moves with the box's low end, the high quarter with its high
// end, the middle in between), on a copy of its mesh while the preview lasts (the research session: a whole-box
// stretch also stretches end brackets). The original (shared between versions) comes back when the preview ends.
const pvGeo = new Map();                                 // part object -> {orig, copy}
function twoEnds(p, sh) {
  let g = pvGeo.get(p);
  if (!g) { g = { orig: p.mesh.geometry, copy: p.mesh.geometry.clone() }; pvGeo.set(p, g); p.mesh.geometry = g.copy; if (p.edges) p.edges.visible = false; }
  const src = g.orig.attributes.position.array, dst = g.copy.attributes.position.array;
  const mn = p.bbox.min.toArray(), mx = p.bbox.max.toArray();
  for (let i = 0; i < 3; i++) {
    const L = mx[i] - mn[i], a = sh[i], b = sh[i + 3];
    for (let v = i; v < src.length; v += 3) {
      const t = L > 1e-6 ? (src[v] - mn[i]) / L : 0, w = t <= 0.25 ? 0 : t >= 0.75 ? 1 : (t - 0.25) * 2;
      dst[v] = src[v] + a + (b - a) * w;
    }
  }
  g.copy.attributes.position.needsUpdate = true; g.copy.computeBoundingBox(); g.copy.computeBoundingSphere();
}
function endTwoEnds(keep) {
  for (const [p, g] of [...pvGeo]) {
    if (keep.has(p)) continue;
    p.mesh.geometry = g.orig; g.copy.dispose(); pvGeo.delete(p);
    if (p.edges) p.edges.visible = showEdges && p.mesh.material.opacity >= 1;
  }
}
function computePreview() {
  pv.A.clear();
  const deformed = new Set();
  const cur = new Map((state.params || []).map(q => [q.name, q.value]));
  for (const [n, { v: t, on }] of [...pv.target]) {      // (dragged on another version, or the program no longer says so)
    const r = $(`#param-box .param[data-n="${CSS.escape(n)}"]`);
    if (on !== V.shown || (!r?.classList.contains('dirty') && cur.has(n) && Math.abs(cur.get(n) - t) > 1e-9)) pv.target.delete(n);
  }
  const pp = probeInfo(), vals = currentInfo()?.param_values;
  if (vals) for (const [n, { v: t }] of [...pv.target]) if (vals[n] != null && Math.abs(vals[n] - t) < 1e-9) pv.target.delete(n);   // (built: done)
  // (a turn is no box shift: an angle or a MOTION parameter waits for its geometry)
  const turns = new Set((state.params || []).filter(q => q.motion || /(^|[\s(,:])(deg|°|rad)($|[\s,;:).])/.test(q.comment || '')).map(q => q.name));
  let stretched = 0;
  if (pp && vals && pv.target.size && pp.d && pp.base) {
    const shift = new Map();
    for (const [n, { v: t }] of pv.target) {
      const d = pp.d[n], bx = pp.boxes[n]; if (!d || !bx || vals[n] == null || turns.has(n)) continue;
      const k = (t - vals[n]) / d; if (!k || !isFinite(k)) continue;
      for (const [part, nb] of Object.entries(bx)) {
        const b0 = pp.base[part]; if (!b0) continue;
        const sh = shift.get(part) || [0, 0, 0, 0, 0, 0]; for (let i = 0; i < 6; i++) sh[i] += k * (nb[i] - b0[i]); shift.set(part, sh);
      }
    }
    for (const [part, sh] of shift) {
      const p = V.parts.get(part); if (!p) continue;
      const mn = p.bbox.min.toArray(), mx = p.bbox.max.toArray(), sc = [], tr = [];
      for (let i = 0; i < 3; i++) {
        const L = mx[i] - mn[i], f = L > 1e-6 ? Math.max(0.02, (L + sh[i + 3] - sh[i]) / L) : 1;
        sc.push(f); tr.push(mn[i] + sh[i] - mn[i] * f);
      }
      const stretch = sc.some(f => Math.abs(f - 1) > 1e-3);
      // (two ends when the middle half can take the change; a large shrink: the whole box scaled)
      const ok = [0, 1, 2].every(i => { const L = mx[i] - mn[i]; return L < 1e-6 || L / 2 + sh[i + 3] - sh[i] > 0.1 * L; });
      if (stretch) stretched++;
      if (stretch && ok) { twoEnds(p, sh); deformed.add(p); pv.A.set(part, new THREE.Matrix4()); }
      else pv.A.set(part, new THREE.Matrix4().makeTranslation(tr[0], tr[1], tr[2]).multiply(new THREE.Matrix4().makeScale(sc[0], sc[1], sc[2])));
    }
  }
  endTwoEnds(deformed);
  const on = pv.A.size > 0;
  if (on !== pv.on) { pv.on = on; $('#pv-chip').classList.toggle('on', on); }
  if (on) { const c = $('#pv-chip'); c.textContent = `Preview · ${pv.A.size} part${pv.A.size > 1 ? 's' : ''} moved${stretched ? ` (${stretched} stretched: ends kept, approximate)` : ''} · building the exact geometry`;
    c.title = 'Moved at once by the measured map (each parameter nudged after the build, the parts it moves compared); the built geometry replaces it'; }
}
function applyTransforms() {
  shadowsChanged();
  const pm = poseMatrices();
  computePreview();
  for (const p of V.parts.values()) {
    const e = (p.explode || new THREE.Vector3()).clone().multiplyScalar(explode.on ? explode.f : 0);
    const M = new THREE.Matrix4().makeTranslation(e.x, e.y, e.z);
    if (pm.has(p.name)) M.multiply(pm.get(p.name));
    if (pv.A.has(p.name)) M.multiply(pv.A.get(p.name));
    p.mesh.matrixAutoUpdate = false; p.mesh.matrix.copy(M); p.mesh.matrixWorldNeedsUpdate = true;
  }
  placeGlyphs(); need(); placeTags();
}
let axisLine = null, axisT = 0;
function showAxis(j) {
  if (axisLine) { axisLine.removeFromParent(); axisLine.geometry.dispose(); }
  const set = V.sets.get(V.shown); if (!set) return;
  const L = set.bbox.getSize(new THREE.Vector3()).length() * 0.35, d = new THREE.Vector3(...j.direction).normalize();
  const c = j.type === 'slide' ? partBox(V.parts.get(j.parts[0]) || [...V.parts.values()][0]).getCenter(new THREE.Vector3()) : new THREE.Vector3(...j.point);
  axisLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([c.clone().addScaledVector(d, -L), c.clone().addScaledVector(d, L)]),
    new THREE.LineDashedMaterial({ color: 0x5aa9ff, dashSize: L / 30, gapSize: L / 50, depthTest: false, transparent: true }));
  axisLine.computeLineDistances(); axisLine.renderOrder = 12; scene.add(axisLine); need();
  clearTimeout(axisT); axisT = setTimeout(() => { axisLine?.removeFromParent(); axisLine = null; need(); }, 1800);
}
function renderPose() {
  const js = jointsDecl(), el = $('#pose-box');
  const sig = js.map(j => j.label + j.range).join('|');
  if (el.dataset.sig === sig) { for (const r of $$('.jrow', el)) { const v = pose[r.dataset.j] || 0; r.querySelector('input[type=range]').value = v; r.querySelector('.jv').textContent = fmt(v, 1); } return; }
  el.dataset.sig = sig;
  if (!js.length) { el.innerHTML = ''; return; }
  el.innerHTML = `<div class="sec" style="margin-top:2px">Pose (JOINTS) <span style="flex:1"></span><button class="btn sm" id="pose-reset">Reset</button></div>
    <div class="help" style="margin-bottom:6px">Moves the parts in the page: no rebuild. Feedback sent from a pose says which pose it was.</div>` +
    js.map(j => `<div class="param jrow" data-j="${esc(j.label)}"><div class="top"><span class="nm">${esc(j.label)}</span><span class="cm" style="margin-left:6px">${j.type === 'slide' ? 'slide, mm' : 'deg'}${j.carry.length ? ` · carries ${j.carry.length}` : ''}</span>
      <span class="jv" style="margin-left:auto;font-family:var(--mono);font-size:12px">${fmt(pose[j.label] || 0, 1)}</span>
      <button class="btn sm ghost janim" title="Animate this joint over its range" style="margin-left:6px;padding:0 6px">&#9654;</button></div>
      <input type="range" min="${Math.min(j.range[0], 0)}" max="${Math.max(j.range[1], 0)}" step="${j.type === 'slide' ? 0.1 : 0.5}" value="${pose[j.label] || 0}"></div>`).join('');
  $('#pose-reset').onclick = () => { for (const k of Object.keys(pose)) delete pose[k]; renderPose(); applyTransforms(); };
}
$('#pose-box').addEventListener('input', e => {
  const r = e.target.closest('.jrow'); if (!r) return;
  const j = jointsDecl().find(x => x.label === r.dataset.j); if (!j) return;
  pose[j.label] = +e.target.value; r.querySelector('.jv').textContent = fmt(+e.target.value, 1);
  showAxis(j); applyTransforms();
});
$('#pose-box').addEventListener('click', e => {
  const b = e.target.closest('.janim'); if (!b) return;
  const j = jointsDecl().find(x => x.label === b.closest('.jrow').dataset.j); if (j) animateJoint(j);
});
$('#pose-box').addEventListener('pointerover', e => { const r = e.target.closest('.jrow'); if (!r) return; const j = jointsDecl().find(x => x.label === r.dataset.j); if (j) showAxis(j); });

// FINISHES: the surface finishes a builder could give a group of parts (spray paint, a foil wrap, stripes of tape); the
// pick re-skins them in the page, no rebuild. Patterns are drawn in the part's own coordinates, so they ride with the part
// through a pose or an explode.
const finishPick = {};                                  // (group -> option index, this page)
function finishesDecl() { const s = V.sets.get(V.afterN ?? V.shown); return s?.info?.geom?.finishes || []; }
// a finish's pattern, drawn in the part's own coordinates about its axis: rings / a spiral of tape, the V-2's checker
// roll pattern, lengthwise pinstripes, a carbon-fibre twill, the crinkle of foil tape (a bumped normal)
const NOISE_GLSL = `float fH(vec3 p){return fract(sin(dot(p,vec3(127.1,311.7,74.7)))*43758.5453);}
float fN(vec3 p){vec3 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);
return mix(mix(mix(fH(i),fH(i+vec3(1,0,0)),f.x),mix(fH(i+vec3(0,1,0)),fH(i+vec3(1,1,0)),f.x),f.y),
mix(mix(fH(i+vec3(0,0,1)),fH(i+vec3(1,0,1)),f.x),mix(fH(i+vec3(0,1,1)),fH(i+vec3(1,1,1)),f.x),f.y),f.z);}`;
function patternShader(m, layers) {
  const ts = Array.isArray(layers) ? layers : layers ? [layers] : [];
  const key = ts.length ? `pat:${JSON.stringify(ts)}` : '';
  if ((m.userData.patKey || '') === key) return;
  m.userData.patKey = key;
  m.customProgramCacheKey = () => key || 'plain';
  m.needsUpdate = true;
  if (!ts.length) { m.onBeforeCompile = () => {}; return; }
  const f = v => (+v).toFixed(3);
  const code = ts.map(t => {
    const c = `vec3(${new THREE.Color(t.color).toArray().map(v => v.toFixed(4)).join(',')})`;
    const a = t.axis ?? 2, u = (a + 1) % 3, w = (a + 2) % 3, P = f(t.pitch), W = f(t.width), N = f(t.count ?? 4);
    const put = `diffuseColor.rgb = mix(diffuseColor.rgb, ${c}, ${f(t.mix ?? 1)});`;
    const body = {
      rings: `if (fract(pS / ${P}) < ${W} / ${P}) ${put}`,
      spiral: `if (fract((pS + pA * ${P}) / ${P}) < ${W} / ${P}) ${put}`,
      seams: `if (fract((pS + pA * ${f(t.twist || 0)} * 6.2831853 * pR) / ${P}) < ${W} / ${P}) ${put}`,
      checker: `if (mod(floor((pS - ${f(t.from ?? 0)}) / ${P}) + floor(pA * ${N}), 2.0) > 0.5) ${put}`,
      stripes: `if (fract(pA * ${N}) * 6.2831853 * pR / ${N} < ${W}) ${put}`,
      band: put,
      carbon: `{ float tw = 5.0, i = floor(pS / tw), j = floor(pA * 6.2831853 * pR / tw), d = mod(floor((i + j) / 2.0), 2.0);
        float l = d > 0.5 ? fract(pS / tw) : fract(pA * 6.2831853 * pR / tw);
        diffuseColor.rgb *= mix(0.5, 2.6, sin(l * 3.14159) * (d > 0.5 ? 1.0 : 0.6)); }`,
      crinkle: `diffuseColor.rgb *= 0.95 + 0.08 * fN(vec3(pS / 9.0, pA * 6.2831853 * pR / 22.0, 0.0));`,
    }[t.kind] || '';
    const lo = t.from == null ? '' : `pS >= ${f(t.from)}`, hi = t.to == null ? '' : `pS <= ${f(t.to)}`;
    const cond = [lo, hi].filter(Boolean).join(' && ');
    return `{ float pS = vTp[${a}], pA = atan(vTp[${u}], vTp[${w}]) / 6.2831853 + 0.5, pR = max(length(vec2(vTp[${u}], vTp[${w}])), 1.0);
${cond ? `if (${cond}) ` : ''}{ ${body} } }`;
  }).join('\n');
  const crinkle = ts.find(t => t.kind === 'crinkle');
  m.onBeforeCompile = sh => {
    sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vTp;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvTp = transformed;');
    sh.fragmentShader = sh.fragmentShader.replace('#include <common>', `#include <common>\nvarying vec3 vTp;\n${NOISE_GLSL}`)
      .replace('#include <color_fragment>', `#include <color_fragment>\n${code}`);
    if (crinkle) {                                      // (foil tape: soft wrinkles running round the tube catch the light)
      const a = crinkle.axis ?? 2, u = (a + 1) % 3, w = (a + 2) % 3;
      sh.fragmentShader = sh.fragmentShader.replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
{ float cS = vTp[${a}], cT = atan(vTp[${u}], vTp[${w}]) * max(length(vec2(vTp[${u}], vTp[${w}])), 1.0);
  vec3 q = vec3(cS / 5.0, cT / 16.0, 0.0), q2 = vec3(cS / 1.8, cT / 5.0, 3.0);
  normal = normalize(normal + 0.13 * vec3(fN(q) - 0.5, fN(q + 17.3) - 0.5, fN(q + 41.7) - 0.5)
    + 0.04 * vec3(fN(q2) - 0.5, fN(q2 + 9.1) - 0.5, fN(q2 + 23.3) - 0.5)); }`);
    }
  };
}
function applyFinishes() {
  for (const g of finishesDecl()) {
    const o = g.options[finishPick[g.group] ?? g.pick]; if (!o) continue;
    for (const n of g.parts) {
      const p = V.parts.get(n), m = p?.mesh?.material; if (!m || m.vertexColors) continue;
      if (!('color0' in p.meta)) p.meta.color0 = p.meta.color;
      const fo = o.parts?.[n] || o;                     // (an option may finish a part differently: a red nose)
      p.meta.color = fo.color || p.meta.color0;
      [m.metalness, m.roughness] = fo.pbr;
      if (!m.userData.placeholder) patternShader(m, fo.pattern);
    }
  }
  applyPartStates();
}
// the Recent card's picture: the current version as the page shows it (finish and all), a centred square, saved with
// the version (view.jpg); sent when the current version is first shown and when a finish is picked
let cardT = null;
function sendCard() {
  clearTimeout(cardT);
  cardT = setTimeout(() => {
    if (V.shown == null || V.shown !== state.current) return;
    renderer.render(scene, camera);
    const W = glc.width, H = glc.height, d = Math.min(W, H), c = document.createElement('canvas'); c.width = c.height = 480;
    const x = c.getContext('2d');
    x.fillStyle = getComputedStyle(root).getPropertyValue('--vp').trim() || '#eef0f3'; x.fillRect(0, 0, 480, 480);
    x.drawImage(glc, (W - d) / 2, (H - d) / 2, d, d, 0, 0, 480, 480);
    api('/api/thumb', { v: V.shown, png: c.toDataURL('image/jpeg', 0.86) });
  }, 1500);
}
function renderFinishes() {
  const fs = finishesDecl(), el = $('#finish-box'); if (!el) return;
  const sig = fs.map(g => g.group + g.options.map(o => o.name).join()).join('|');
  if (el.dataset.sig === sig) return;
  el.dataset.sig = sig;
  el.innerHTML = !fs.length ? '' : `<div class="sec" style="margin-top:2px">Finish</div>
    <div class="help" style="margin-bottom:6px">How the outside is finished. A pick re-skins the parts here: no rebuild.</div>` +
    fs.map(g => { const k = finishPick[g.group] ?? g.pick;
      return `<div class="param fin" data-g="${esc(g.group)}"><div class="top"><span class="nm">${esc(g.group)}</span><span class="cm" style="margin-left:6px">${g.parts.length} part${g.parts.length > 1 ? 's' : ''}</span></div>
      <select style="width:100%;margin:4px 0">${g.options.map((o, i) => `<option value="${i}"${i === k ? ' selected' : ''}>${esc(o.name)}</option>`).join('')}</select>
      <div class="help fhow">${esc(g.options[k]?.how || '')}</div></div>`; }).join('');
}
document.addEventListener('change', e => {
  const r = e.target.closest('#finish-box .fin'); if (!r) return;
  const g = finishesDecl().find(x => x.group === r.dataset.g); if (!g) return;
  finishPick[g.group] = +e.target.value;
  r.querySelector('.fhow').textContent = g.options[+e.target.value]?.how || '';
  applyFinishes(); sendCard();
});

// ------------------------------------------------------------------------------------------------ joint glyphs (as in Fusion)
// Each joint drawn on the model: a ring about a revolute axis (with the axis dashed through it), a double arrow along
// a slide. Drag a glyph to drive the joint (clamped to its range), double-click it to animate it over the range.
// A glyph rides on the joints that carry its part (its frame = every other joint's pose).
const jg = { on: false, items: [], hover: null, drag: null, anim: 0 };
const JG_COL = 0x3d8bfd, JG_HOT = 0xf08c2e;
function moversBox(j) {                                 // (a joint whose own part is missing: the parts it moves)
  const b = new THREE.Box3();
  for (const n of [...j.parts, ...j.carry]) { const p = V.parts.get(n); if (p) b.union(p.bbox); }
  return b;
}
function buildGlyphs() {
  for (const it of jg.items) { it.g.removeFromParent(); it.g.traverse(o => { o.geometry?.dispose(); o.material?.dispose(); }); }
  jg.items = []; jg.hover = null;
  if (!jg.on) { need(); return; }
  const set = V.sets.get(V.shown); if (!set) return;
  const S = set.bbox.getSize(new THREE.Vector3()).length();
  for (const j of jointsDecl()) {
    const own = V.parts.get(j.parts[0]), b = own ? own.bbox.clone() : moversBox(j); if (b.isEmpty()) continue;   // (on its own part, small)
    const c = b.getCenter(new THREE.Vector3()), d = new THREE.Vector3(...j.direction).normalize(), g = new THREE.Group();
    const mat = () => new THREE.MeshBasicMaterial({ color: JG_COL, depthTest: false, transparent: true, opacity: 0.9 });
    const r = Math.min(Math.max(b.getSize(new THREE.Vector3()).length() * 0.25, S * 0.02), S * 0.045);
    if (j.type === 'slide') {
      const L = r * 1.6, shaft = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.04, r * 0.04, 2 * L, 8), mat());
      g.add(shaft);
      for (const s of [1, -1]) { const h = new THREE.Mesh(new THREE.ConeGeometry(r * 0.13, r * 0.35, 12), mat()); h.position.y = s * L; if (s < 0) h.rotation.z = Math.PI; g.add(h); }
      g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d); g.position.copy(c);
    } else {
      const p = new THREE.Vector3(...j.point), o = p.clone().addScaledVector(d, c.clone().sub(p).dot(d));   // (the axis, level with the parts)
      g.add(new THREE.Mesh(new THREE.TorusGeometry(r, r * 0.045, 8, 48), mat()));
      g.add(new THREE.Mesh(new THREE.TorusGeometry(r, r * 0.18, 6, 32), new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false, depthTest: false })));   // (an easier grab)
      const tip = new THREE.Mesh(new THREE.ConeGeometry(r * 0.12, r * 0.3, 12), mat());      // (the + direction)
      tip.position.set(0, r, 0); tip.rotation.z = Math.PI / 2; g.add(tip);
      const ax = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, -r * 1.6), new THREE.Vector3(0, 0, r * 1.6)]),
        new THREE.LineDashedMaterial({ color: JG_COL, dashSize: r / 8, gapSize: r / 12, depthTest: false, transparent: true }));
      ax.computeLineDistances(); g.add(ax);
      g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), d); g.position.copy(o);
    }
    g.renderOrder = 13; g.traverse(m => { m.renderOrder = 13; m.userData.joint = j.label; });
    g.matrixAutoUpdate = false; g.updateMatrix(); g.userData.base = g.matrix.clone();
    overlay.add(g); jg.items.push({ j, g, r });
  }
  placeGlyphs(); need();
}
function placeGlyphs() {
  for (const it of jg.items) {
    const M = poseMatrices(it.j.label).get(it.j.parts[0]) || new THREE.Matrix4();
    const e = (V.parts.get(it.j.parts[0])?.explode || new THREE.Vector3()).clone().multiplyScalar(explode.on ? explode.f : 0);
    it.g.matrix.copy(new THREE.Matrix4().makeTranslation(e.x, e.y, e.z).multiply(M).multiply(it.g.userData.base)); it.g.matrixWorldNeedsUpdate = true;
    const hot = jg.hover === it.j.label || jg.drag?.it === it;
    it.g.traverse(m => m.material?.color?.setHex(hot ? JG_HOT : JG_COL));
  }
}
function pickGlyph(x, y) {
  if (!jg.items.length) return null;
  ray.setFromCamera(ndc(x, y), camera);
  ray.params.Line = { threshold: 0 };
  const h = ray.intersectObjects(jg.items.map(i => i.g), true)[0];
  return h ? jg.items.find(i => i.j.label === h.object.userData.joint) : null;
}
function setJoint(j, u) {
  const lo = Math.min(j.range[0], 0), hi = Math.max(j.range[1], 0);
  pose[j.label] = Math.min(hi, Math.max(lo, u)); renderPose(); applyTransforms();
}
function jointTip(it, x, y) {
  const tip = $('#hover'), r = vp.getBoundingClientRect();
  tip.style.display = 'block'; tip.style.left = (x - r.left) + 'px'; tip.style.top = (y - r.top) + 'px';
  tip.textContent = `${it.j.label}  ${fmt(pose[it.j.label] || 0, 1)} ${it.j.type === 'slide' ? 'mm' : '°'}  [${it.j.range.map(v => fmt(v, 0)).join(' .. ')}]  drag · double-click animates`;
}
function axisWorld(it) {                                 // the glyph's centre and axis direction, as now placed
  const o = new THREE.Vector3().setFromMatrixPosition(it.g.matrix);
  const d = new THREE.Vector3(...(it.j.type === 'slide' ? [0, 1, 0] : [0, 0, 1])).transformDirection(it.g.matrix);
  return [o, d];
}
function dragPoint(it, x, y) {                           // revolute: the cursor on the ring's plane; slide: along the axis
  ray.setFromCamera(ndc(x, y), camera);
  const [o, d] = axisWorld(it);
  if (it.j.type === 'slide') {                           // (closest point of the cursor's ray to the axis line)
    const w = ray.ray.origin.clone().sub(o), b = ray.ray.direction.dot(d), den = 1 - b * b; if (den < 1e-6) return null;
    return (d.dot(w) - b * ray.ray.direction.dot(w)) / den;
  }
  const pl = new THREE.Plane().setFromNormalAndCoplanarPoint(d, o), q = new THREE.Vector3();
  return ray.ray.intersectPlane(pl, q) ? q.sub(o) : null;
}
vp.addEventListener('pointerdown', e => {
  if (!jg.on || e.button !== 0 || mode !== 'orbit') return;
  const it = pickGlyph(e.clientX, e.clientY); if (!it) return;
  e.stopPropagation(); e.preventDefault(); cancelAnimationFrame(jg.anim);
  const p0 = dragPoint(it, e.clientX, e.clientY); if (p0 == null) return;
  jg.drag = { it, p0, u0: pose[it.j.label] || 0 }; vp.setPointerCapture(e.pointerId); placeGlyphs(); need();
}, true);
vp.addEventListener('pointermove', e => {
  if (!jg.on) return;
  if (jg.drag) {
    e.stopPropagation();
    const { it, p0, u0 } = jg.drag, p = dragPoint(it, e.clientX, e.clientY); if (p == null) return;
    if (it.j.type === 'slide') setJoint(it.j, u0 + (p - p0));
    else { const [, d] = axisWorld(it); const a = Math.atan2(p0.clone().cross(p).dot(d), p0.dot(p)) * 180 / Math.PI; setJoint(it.j, u0 + a); }
    jointTip(it, e.clientX, e.clientY); return;
  }
  if (e.buttons) return;
  const it = pickGlyph(e.clientX, e.clientY), h = it ? it.j.label : null;
  if (h !== jg.hover) { jg.hover = h; placeGlyphs(); need(); }
  if (it) { e.stopPropagation(); jointTip(it, e.clientX, e.clientY); }
}, true);
vp.addEventListener('pointerup', e => { if (!jg.drag) return; e.stopPropagation(); jg.drag = null; downAt = null; placeGlyphs(); need(); }, true);
vp.addEventListener('dblclick', e => { const it = jg.on && pickGlyph(e.clientX, e.clientY); if (it) { e.stopPropagation(); animateJoint(it.j); } }, true);
function animateJoint(j) {                               // 0 -> one end -> the other -> 0, ~3 s
  cancelAnimationFrame(jg.anim);
  const lo = Math.min(j.range[0], 0), hi = Math.max(j.range[1], 0), t0 = performance.now(), T = 3000;
  const step = now => {
    const t = Math.min(1, (now - t0) / T), s = Math.sin(t * 2 * Math.PI);
    setJoint(j, s >= 0 ? s * hi : -s * lo);
    if (t < 1) jg.anim = requestAnimationFrame(step); else setJoint(j, 0);
  };
  jg.anim = requestAnimationFrame(step);
}
function updateJointsButton() { const has = jointsDecl().length > 0; $('#btn-joints').style.display = has ? '' : 'none'; if (!has && jg.on) { jg.on = false; $('#btn-joints').classList.remove('on'); } buildGlyphs(); }
$('#btn-joints').onclick = () => { jg.on = !jg.on; $('#btn-joints').classList.toggle('on', jg.on); buildGlyphs(); if (jg.on) openTab('params'); };

// ------------------------------------------------------------------------------------------------ the motion player
const motion = { on: false, v: null, param: null, frames: [], values: [], k: 0, playing: false, timer: 0, n: 0, dir: 1 };
function motionDecl() { const i = currentInfo() || infoCache.get(state.current); return i?.geom?.motion || []; }
function updateMotionButton() { const has = motionDecl().length > 0; $('#btn-motion').style.display = has ? '' : 'none'; if (!has && motion.on) stopMotion(); }
async function startMotion(param) {
  const decl = motionDecl(); if (!decl.length) return;
  param = param || motion.param || decl[0].param;
  Object.assign(motion, { on: true, v: V.shown, param, frames: [], values: [], k: 0, n: 0, sweep: (motion.sweep || 0) + 1 });
  $('#mo-param').innerHTML = decl.map(m => `<option ${m.param === param ? 'selected' : ''}>${esc(m.param)}</option>`).join('');
  $('#btn-motion').classList.add('on'); $('#sub-motion').classList.add('on'); closeOtherSubs('sub-motion');
  $('#mo-status').textContent = 'sweeping...'; $('#mo-k').value = 0;
  const r = await api('/api/motion', { v: V.shown, param, frames: 16 });
  if (!r.ok) { toast('Motion: ' + esc(r.error), 'bad'); stopMotion(); return; }
  motion.n = r.frames; $('#mo-k').max = r.frames - 1;
}
function stopMotion() {
  motion.on = false; motion.playing = false; clearInterval(motion.timer);
  $('#btn-motion').classList.remove('on'); $('#sub-motion').classList.remove('on'); $('#mo-play use').setAttribute('href', '#i-play');
  const set = V.sets.get(V.shown); if (set) { model.clear(); model.add(set.group); V.parts = set.parts; applySection(); applyExplode(); applyPartStates(); }
  for (const f of motion.frames) if (f) disposeSet(f);
  motion.frames = []; need();
}
async function onMotionFrame(ev) {
  if (!motion.on || ev.v !== motion.v || ev.param !== motion.param) return;
  const sweep = motion.sweep;
  motion.n = ev.n_frames; $('#mo-k').max = ev.n_frames - 1; motion.values[ev.k] = ev.value;
  if (ev.error) { $('#mo-status').textContent = `frame ${ev.k + 1}: ${ev.error.slice(0, 60)}`; return; }
  const geom = await api(`/files/${ev.dir}/geom.json`);
  const set = await loadSet(`${ev.v}:${ev.param}:${ev.k}`, { dir: ev.dir, geom }, { keep: false });
  if (!motion.on || motion.sweep !== sweep) { disposeSet(set); return; }
  set.order = set.order || [];
  motion.frames[ev.k] = set;
  const got = motion.frames.filter(Boolean).length;
  $('#mo-status').textContent = got < motion.n ? `${got} / ${motion.n} poses` : `${motion.n} poses`;
  if (got === 1 || (!motion.playing && ev.k === +$('#mo-k').value)) showFrame(ev.k);
}
function showFrame(k) {
  const f = motion.frames[k]; if (!f) return;
  motion.k = k; $('#mo-k').value = k;
  $('#mo-val').textContent = `${motion.param} = ${fmt(motion.values[k], 2)}`;
  model.clear(); model.add(f.group); V.parts = f.parts;
  applySection(); applyExplode(); applyPartStates(); need();
}
function playStep() {
  const have = motion.frames.map((f, i) => f ? i : -1).filter(i => i >= 0); if (have.length < 2) return;
  let i = have.indexOf(motion.k); if (i < 0) i = 0;
  if (i + motion.dir >= have.length || i + motion.dir < 0) motion.dir *= -1;
  showFrame(have[i + motion.dir]);
}
// drag the mechanism (as Fusion's drive joint): with the motion on, grab a part that moves and the pose follows the
// cursor: the pose shown is the one whose grabbed point (the part's box centre, offset as grabbed) is nearest it
function partCentreOn(f, name) { const p = f?.parts.get(name); if (!p) return null; return p.bbox.getCenter(new THREE.Vector3()).project(camera); }
let moDrag = null;
vp.addEventListener('pointerdown', e => {
  if (!motion.on || e.button !== 0 || mode !== 'orbit' || jg.drag) return;
  const h = pick(e.clientX, e.clientY); if (!h) return;
  const have = motion.frames.map((f, i) => f ? i : -1).filter(i => i >= 0); if (have.length < 2) return;
  const c = have.map(i => partCentreOn(motion.frames[i], h.part)).filter(Boolean);
  if (c.length < 2 || Math.max(...c.map(q => q.distanceTo(c[0]))) < 0.01) return;   // (a part that does not move: orbit)
  const here = partCentreOn(motion.frames[motion.k], h.part), at = ndc(e.clientX, e.clientY);
  moDrag = { part: h.part, off: here ? new THREE.Vector2(here.x - at.x, here.y - at.y) : new THREE.Vector2() };
  e.stopPropagation(); e.preventDefault(); vp.setPointerCapture(e.pointerId);
  if (motion.playing) $('#mo-play').click();
}, true);
vp.addEventListener('pointermove', e => {
  if (!moDrag) return; e.stopPropagation();
  const at = ndc(e.clientX, e.clientY).add(moDrag.off);
  let best = -1, bd = Infinity;
  motion.frames.forEach((f, i) => { const q = f && partCentreOn(f, moDrag.part); if (q) { const d = Math.hypot(q.x - at.x, q.y - at.y); if (d < bd) { bd = d; best = i; } } });
  if (best >= 0 && best !== motion.k) showFrame(best);
}, true);
vp.addEventListener('pointerup', e => { if (moDrag) { e.stopPropagation(); moDrag = null; downAt = null; } }, true);
$('#btn-motion').onclick = () => motion.on ? stopMotion() : startMotion();
$('#mo-param').onchange = e => { for (const f of motion.frames) if (f) disposeSet(f); startMotion(e.target.value); };
$('#mo-k').oninput = e => { const k = +e.target.value; if (motion.frames[k]) showFrame(k); };
$('#mo-play').onclick = () => {
  motion.playing = !motion.playing; $('#mo-play use').setAttribute('href', motion.playing ? '#i-pause' : '#i-play');
  clearInterval(motion.timer); if (motion.playing) motion.timer = setInterval(playStep, 90);
};
$('#btn-edges').onclick = () => { showEdges = !showEdges; $('#btn-edges').classList.toggle('on', showEdges); applyPartStates(); };
function closeOtherSubs(keep) {
  for (const id of ['sub-section', 'sub-explode', 'sub-compare', 'sub-motion']) if (id !== keep && $('#' + id).classList.contains('on')) {
    // (each tool's bar is its own; showing one keeps the others' state but folds their bar)
    $('#' + id).classList.remove('on');
  }
}

// ------------------------------------------------------------------------------------------------ before / after
const cmp = { on: false, which: 'after' };
function ghostParts() { const s = V.sets.get(V.before); return s && ghostG.children.includes(s.group) ? [...s.parts.values()] : []; }
let cmpSeq = 0;
async function setCompare(which) {
  const seq = ++cmpSeq;
  cmp.which = which;
  $$('#cmp-seg button').forEach(b => b.classList.toggle('on', b.dataset.c === which));
  const after = V.sets.get(V.afterN ?? V.shown);
  const bn = prevVersionOf(after?.n);
  if (bn == null) { $('#cmp-what').textContent = '(no earlier version with geometry)'; return; }
  V.before = bn;
  const before = V.sets.get(bn) || await loadSet(bn, await api(`/api/version/${bn}`));
  if (seq !== cmpSeq || !cmp.on) return;                // (a newer choice came while this one loaded)
  const nchg = [...after.parts.values()].filter(p => { const q = before.parts.get(p.name); return !q || (p.sha && q.sha && p.sha !== q.sha); }).length
    + [...before.parts.keys()].filter(n => !after.parts.has(n)).length;
  $('#cmp-which').textContent = which === 'before' ? vname(bn) : which === 'ghost' ? `${vname(after.n)} over ${vname(bn)}` : vname(after.n);
  $('#cmp-what').textContent = which === 'ghost' || which === 'after' ? `· ${nchg} changed (blue: before)` : `· ${nchg} changed (orange: after)`;
  ghostG.clear(); model.clear();
  if (which === 'before') { model.add(before.group); V.parts = before.parts; }
  else { model.add(after.group); V.parts = after.parts; }
  // the other version's changed parts as a ghost: Overlay and After show the old ones (blue), Before the new ones
  // (orange), so a change reads against what it replaced in every mode
  const ghostOf = (g, other, color, op) => {
    ghostG.add(g.group);
    for (const p of g.parts.values()) { p.mesh.material.transparent = true; p.mesh.material.opacity = op; p.mesh.material.color.set(color); p.mesh.material.depthWrite = false; const q = other.parts.get(p.name); p.mesh.visible = !q || !p.sha || p.sha !== q.sha; if (p.edges) p.edges.visible = false; p.mesh.castShadow = false; p.mesh.material.emissiveIntensity = 0; p.mesh.matrixAutoUpdate = false; p.mesh.matrix.identity(); p.mesh.matrixWorldNeedsUpdate = true; }
  };
  for (const g of [before, after]) for (const p of g.parts.values()) { p.mesh.material.color.set(baseColor(p)); }
  if (which === 'ghost') ghostOf(before, after, 0x5aa9ff, 0.18);
  else if (which === 'after') ghostOf(before, after, 0x5aa9ff, 0.12);
  else ghostOf(after, before, 0xff8a3d, 0.14);
  applySection(); applyExplode(); applyPartStates(); need();
}
$('#btn-compare').onclick = () => {
  cmp.on = !cmp.on; $('#btn-compare').classList.toggle('on', cmp.on); $('#sub-compare').classList.toggle('on', cmp.on);
  if (cmp.on) { V.afterN = V.shown; closeOtherSubs('sub-compare'); setCompare('ghost'); }
  else { const a = V.sets.get(V.afterN); ghostG.clear(); if (a) { for (const p of V.sets.get(V.before)?.parts.values() || []) p.mesh.material.color.set(baseColor(p)); showSet(a); } V.afterN = null; }
};
$$('#cmp-seg button').forEach(b => b.onclick = () => setCompare(b.dataset.c));
function prevVersionOf(n) {
  if (n == null) return null;
  const vs = state.versions.filter(v => v.n < n && ['done', 'interrupted', 'geometry', 'checks', 'renders'].includes(v.status)).map(v => v.n);
  return vs.length ? vs[vs.length - 1] : null;
}

// ------------------------------------------------------------------------------------------------ measure
const meas = { a: null, items: [] };
const agentMarks = [];                                  // (points the agent showed with say --at)
function measureClick(h) {
  if (!h) return;
  if (!meas.a) { meas.a = h; addDot(h.world, 0xe2b45c); meas.hint = { mid: h.world.clone(), text: `${h.part} (${h.point.toArray().map(v => v.toFixed(1)).join(', ')}) · pick the second point` }; placeTags(); return; }
  meas.hint = null;
  const a = meas.a, b = h; meas.a = null;
  const g = new THREE.BufferGeometry().setFromPoints([a.world, b.world]);
  const line = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0xb9852c, depthTest: false, transparent: true }));
  line.renderOrder = 10; overlay.add(line); addDot(b.world, 0xe2b45c);
  const d = b.point.clone().sub(a.point);
  meas.items.push({ line, mid: a.world.clone().add(b.world).multiplyScalar(0.5), text: `${d.length().toFixed(2)} mm   Δ ${d.x.toFixed(1)}, ${d.y.toFixed(1)}, ${d.z.toFixed(1)}` });
  placeTags(); need();
}
function addDot(p, col) {
  const s = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12), new THREE.MeshBasicMaterial({ color: col, depthTest: false }));
  const set = V.sets.get(V.shown); const r = set ? set.bbox.getSize(new THREE.Vector3()).length() : 100;
  s.scale.setScalar(r * 0.007); s.position.copy(p); s.renderOrder = 11; overlay.add(s); need();
}
function clearMeasure() { meas.a = null; meas.hint = null; meas.items = []; overlay.clear(); for (const pin of pins) overlay.add(pin.dot); placeTags(); need(); }

// ------------------------------------------------------------------------------------------------ the annotation layer: draw on the view
let mode = 'orbit', tool = 'circle', prewarmedFor = null, composerAsked = false;
const COLORS = ['#ff3b30', '#ff9f0a', '#ffd60a', '#32d74b', '#0a84ff', '#bf5af2'];
let inkColor = COLORS[0];
$('#swatches').innerHTML = COLORS.map((c, i) => `<button data-c="${c}" class="${i ? '' : 'on'}" style="background:${c}"></button>`).join('');
$('#swatches').onclick = e => { const b = e.target.closest('button'); if (!b) return; inkColor = b.dataset.c; $$('#swatches button').forEach(x => x.classList.toggle('on', x === b)); };
const marks = []; marks.cam = null;
const pins = [];
function setMode(m, t) {
  if (m === 'measure' && mode === 'measure') m = 'orbit';
  mode = m; if (t) tool = t;
  vp.classList.toggle('drawing', m === 'draw'); vp.classList.toggle('measuring', m === 'measure'); vp.classList.toggle('pinning', m === 'pin');
  controls.enabled = m !== 'draw';
  $$('#toolbar .tb[data-mode]').forEach(b => b.classList.toggle('on', b.dataset.mode === m && (m !== 'draw' || b.dataset.tool === tool)));
  if (m !== 'measure') clearMeasure();
  if ((m === 'draw' || m === 'pin') && state.llm && prewarmedFor !== state.hash) { prewarmedFor = state.hash; api('/api/prewarm', {}); }
  if (m === 'draw' && marks.length && marks.cam && !camSame(marks.cam)) { setCam(marks.cam); inkVisible(true); }
  updateComposer(); renderInspector();
}
$$('#toolbar .tb[data-mode]').forEach(b => b.onclick = () => setMode(b.dataset.mode, b.dataset.tool));
function camSame(c) {
  return c && camera.position.distanceTo(new THREE.Vector3(...c.position)) < 1e-3 * (1 + camera.position.length()) &&
    controls.target.distanceTo(new THREE.Vector3(...c.target)) < 1e-3 * (1 + controls.target.length());
}
let inkShown = true;
function inkVisible(v) { if (inkShown === v) return; inkShown = v; ink.style.opacity = v ? 1 : 0; $$('.tag3d.mark').forEach(t => t.style.display = v ? '' : 'none'); updateComposer(); }
const ctx = ink.getContext('2d');
let cur = null;
ink.addEventListener('pointerdown', e => {
  if (mode !== 'draw' || e.button !== 0) return;
  ink.setPointerCapture(e.pointerId);
  if (marks.length && marks.cam && !camSame(marks.cam)) { marks.length = 0; marks.cam = null; renderMarkTags(); }
  const r = vp.getBoundingClientRect();
  cur = { kind: tool, color: inkColor, pts: [[e.clientX - r.left, e.clientY - r.top]] };
});
ink.addEventListener('pointermove', e => {
  if (!cur) return;
  const r = vp.getBoundingClientRect(), p = [e.clientX - r.left, e.clientY - r.top];
  if (cur.kind === 'pen') cur.pts.push(p); else cur.pts[1] = p;
  drawInk();
});
ink.addEventListener('pointerup', () => {
  if (!cur) return;
  const m = cur; cur = null;
  // a click, not a drag: a circle (or box) of a default size round the spot, so the part under it is attached
  const far = Math.max(0, ...m.pts.map(q => Math.hypot(q[0] - m.pts[0][0], q[1] - m.pts[0][1])));
  if (far < 6) {
    if (m.kind === 'arrow') { drawInk(); toast('Drag to draw an arrow: from where to where.'); return; }
    const [x, y] = m.pts[0], R = 40;
    m.kind = m.kind === 'box' ? 'box' : 'circle'; m.pts = [[x - R, y - R], [x + R, y + R]]; m.clicked = true;
  } else if (m.kind === 'pen' && m.pts.length < 3) { drawInk(); return; }
  if (m.kind === 'pen') {                                   // (a scribble that closes on itself is a lasso)
    const a = m.pts[0], b = m.pts[m.pts.length - 1];
    const span = Math.max(...m.pts.map(p => Math.hypot(p[0] - a[0], p[1] - a[1])));
    if (Math.hypot(a[0] - b[0], a[1] - b[1]) < Math.max(24, span * 0.25) && span > 30) m.kind = 'lasso';
  }
  if (!marks.length) marks.cam = camState();
  marks.push(m); analyseMark(m); drawInk(); coach(false);
});
function coach(show) {                                 // (seen once, on any viewer: a cookie spans every port, storage
  const el = $('#coach'); if (!el) return;              //  does not; a toolbar click or a panel opening also hides it)
  if (!show) { if (el.classList.contains('on')) { el.classList.remove('on'); document.cookie = 'studio_coach=1; max-age=31536000; path=/'; } return; }
  if (document.cookie.includes('studio_coach=1')) return;
  el.classList.add('on'); setTimeout(() => coach(false), 20000);
  document.querySelector('#toolbar')?.addEventListener('click', () => coach(false), { once: true });
  new MutationObserver((_, ob) => { if (document.querySelector('.subbar.on')) { coach(false); ob.disconnect(); } })
    .observe(document.body, { subtree: true, attributes: true, attributeFilter: ['class'] });
}
$('#coach')?.addEventListener('click', e => { if (e.target.closest('.x')) coach(false); });
setTimeout(() => coach(true), 1200);
function shapePath(c, m, s = 1) {
  const P0 = m.pts[0].map(v => v * s), P1 = (m.pts[1] || m.pts[0]).map(v => v * s);
  c.beginPath();
  if (m.kind === 'circle') { const cx = (P0[0] + P1[0]) / 2, cy = (P0[1] + P1[1]) / 2; c.ellipse(cx, cy, Math.abs(P1[0] - P0[0]) / 2 + 0.1, Math.abs(P1[1] - P0[1]) / 2 + 0.1, 0, 0, Math.PI * 2); }
  else if (m.kind === 'box') { c.rect(Math.min(P0[0], P1[0]), Math.min(P0[1], P1[1]), Math.abs(P1[0] - P0[0]), Math.abs(P1[1] - P0[1])); }
  else if (m.kind === 'arrow') { c.moveTo(P0[0], P0[1]); c.lineTo(P1[0], P1[1]); }
  else { m.pts.forEach((p, i) => i ? c.lineTo(p[0] * s, p[1] * s) : c.moveTo(p[0] * s, p[1] * s)); if (m.kind === 'lasso') c.closePath(); }
}
function drawMark(c, m, s = 1) {
  c.save(); c.lineCap = 'round'; c.lineJoin = 'round'; c.strokeStyle = m.color; c.lineWidth = 3.2 * s;
  c.shadowColor = 'rgba(0,0,0,.35)'; c.shadowBlur = 3 * s;
  shapePath(c, m, s); c.stroke();
  if (m.kind === 'lasso' || m.kind === 'circle' || m.kind === 'box') { c.globalAlpha = 0.08; c.fillStyle = m.color; c.fill(); c.globalAlpha = 1; }
  if (m.kind === 'arrow') {
    const [a, b] = [m.pts[0].map(v => v * s), m.pts[1].map(v => v * s)], ang = Math.atan2(b[1] - a[1], b[0] - a[0]), L = 16 * s;
    c.beginPath(); c.moveTo(b[0], b[1]); c.lineTo(b[0] - L * Math.cos(ang - 0.45), b[1] - L * Math.sin(ang - 0.45));
    c.lineTo(b[0] - L * Math.cos(ang + 0.45), b[1] - L * Math.sin(ang + 0.45)); c.closePath(); c.fillStyle = m.color; c.fill();
  }
  if (m.n) {                                             // (its number, for the instruction text)
    const lb = labelAt(m).map(v => v * s);
    c.shadowBlur = 0; c.fillStyle = m.color; c.beginPath(); c.arc(lb[0], lb[1], 9 * s, 0, 7); c.fill();
    c.fillStyle = '#fff'; c.font = `700 ${11 * s}px IBM Plex Sans, sans-serif`; c.textAlign = 'center'; c.textBaseline = 'middle'; c.fillText(String(m.n), lb[0], lb[1] + 0.5 * s);
  }
  c.restore();
}
function labelAt(m) {
  const a = m.pts[0], b = m.pts[1] || a;
  if (m.kind === 'arrow') return a;
  if (m.kind === 'circle' || m.kind === 'box') return [Math.min(a[0], b[0]), Math.min(a[1], b[1])];
  let best = m.pts[0]; for (const p of m.pts) if (p[1] < best[1]) best = p; return best;
}
function drawInk() {
  const pr = ink.width / Math.max(1, vp.clientWidth);
  ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.clearRect(0, 0, ink.width, ink.height);
  for (const m of marks) drawMark(ctx, m, pr);
  if (cur) drawMark(ctx, cur, pr);
}
$('#btn-undo-mark').onclick = () => { marks.pop(); if (!marks.length) marks.cam = null; renumber(); drawInk(); renderMarkTags(); updateComposer(); };
$('#btn-clear-marks').onclick = () => clearMarks();
function clearMarks() { marks.length = 0; marks.cam = null; for (const p of pins.splice(0)) p.dot.removeFromParent(); drawInk(); renderMarkTags(); placeTags(); inkVisible(true); updateComposer(); need(); }
function renumber() { let k = 0; for (const m of marks) m.n = ++k; }

// which parts a mark covers: an ID pass (each part drawn in its own flat colour) read back under the mark's shape
const idTarget = new THREE.WebGLRenderTarget(4, 4);
const idMats = [];
function idPass() {
  const w = glc.width, h = glc.height;
  if (idTarget.width !== w || idTarget.height !== h) idTarget.setSize(w, h);
  const list = [...V.parts.values()];
  const saved = [];
  list.forEach((p, i) => {
    if (!idMats[i]) idMats[i] = new THREE.MeshBasicMaterial();
    const id = i + 1; idMats[i].color.setRGB((id & 255) / 255, ((id >> 8) & 255) / 255, ((id >> 16) & 255) / 255, THREE.LinearSRGBColorSpace);
    idMats[i].clippingPlanes = p.mesh.material.clippingPlanes;
    saved.push([p, p.mesh.material, p.mesh.visible]);
    p.mesh.material = idMats[i];
    p.mesh.visible = p.mesh.visible && (saved[i][1].opacity >= 1);
    if (p.edges) p.edges.visible = false; p.cap.visible = false;
  });
  const vis = [grid.visible, ground.visible, ghostG.visible, overlay.visible, scene.environment, scene.background];
  grid.visible = ground.visible = ghostG.visible = overlay.visible = false; scene.environment = null;
  const tm = renderer.toneMapping, oc = renderer.outputColorSpace;
  renderer.toneMapping = THREE.NoToneMapping; renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
  renderer.setRenderTarget(idTarget); renderer.setClearColor(0x000000, 0); renderer.clear(); renderer.render(scene, camera); renderer.setRenderTarget(null);
  renderer.toneMapping = tm; renderer.outputColorSpace = oc;
  [grid.visible, ground.visible, ghostG.visible, overlay.visible, scene.environment] = vis;
  for (const [p, m, v] of saved) { p.mesh.material = m; p.mesh.visible = v; }
  applyPartStates(); applySection();
  return list;
}
function analyseMark(m) {
  const list = idPass();
  const pr = glc.width / Math.max(1, vp.clientWidth);
  const xs = m.pts.map(p => p[0]), ys = m.pts.map(p => p[1]);
  const pad = 16;
  let x0 = Math.max(0, Math.floor((Math.min(...xs) - pad) * pr)), y0 = Math.max(0, Math.floor((Math.min(...ys) - pad) * pr));
  let x1 = Math.min(glc.width, Math.ceil((Math.max(...xs) + pad) * pr)), y1 = Math.min(glc.height, Math.ceil((Math.max(...ys) + pad) * pr));
  if (m.kind === 'arrow') { const t = m.pts[1]; x0 = Math.max(0, Math.floor((t[0] - 18) * pr)); x1 = Math.min(glc.width, Math.ceil((t[0] + 18) * pr)); y0 = Math.max(0, Math.floor((t[1] - 18) * pr)); y1 = Math.min(glc.height, Math.ceil((t[1] + 18) * pr)); }
  const w = Math.max(1, x1 - x0), h = Math.max(1, y1 - y0);
  const buf = new Uint8Array(w * h * 4);
  renderer.readRenderTargetPixels(idTarget, x0, glc.height - y1, w, h, buf);
  // the mark's own area as a mask (filled shapes; a stroke 22 px wide; a disc at an arrow's tip)
  const mc = document.createElement('canvas'); mc.width = w; mc.height = h;
  const mx = mc.getContext('2d'); mx.translate(-x0, -y0);
  if (m.kind === 'arrow') { const t = m.pts[1]; mx.beginPath(); mx.arc(t[0] * pr, t[1] * pr, 16 * pr, 0, 7); mx.fill(); }
  else if (m.kind === 'pen') { mx.lineWidth = 22 * pr; mx.lineCap = 'round'; mx.lineJoin = 'round'; shapePath(mx, m, pr); mx.stroke(); }
  else { shapePath(mx, m, pr); mx.fill(); }
  const mask = mx.getImageData(0, 0, w, h).data;
  const counts = new Map(); let inside = 0; const samples = [];
  for (let yy = 0; yy < h; yy++) for (let xx = 0; xx < w; xx++) {
    const mi = ((h - 1 - yy) * w + xx) * 4;             // (mask rows run top-down, the read-back bottom-up)
    if (mask[mi + 3] < 128) continue;
    inside++;
    const i = (yy * w + xx) * 4;
    const id = buf[i] | (buf[i + 1] << 8) | (buf[i + 2] << 16);
    if (!id || buf[i + 3] < 128) continue;
    counts.set(id, (counts.get(id) || 0) + 1);
    if ((xx * 7 + yy * 13) % 97 === 0) samples.push([x0 + xx, y0 + (h - 1 - yy)]);
  }
  const hit = [...counts.values()].reduce((a, b) => a + b, 0);
  m.parts = [...counts.entries()].sort((a, b) => b[1] - a[1]).map(([id, c]) => ({ name: list[id - 1]?.name, share: c / Math.max(1, hit), bought: !!list[id - 1]?.meta?.purchased })).filter(p => p.name && p.share >= 0.01);
  m.coverage = inside ? hit / inside : 0;
  // 3D points: a few rays inside the mark (spread out), and the centre
  const r = glc.getBoundingClientRect(), pts = [];
  const step = Math.max(1, Math.floor(samples.length / 14));
  for (let i = 0; i < samples.length && pts.length < 16; i += step) {
    const s = samples[i], h3 = pick(r.left + s[0] / pr, r.top + s[1] / pr); if (h3) pts.push(h3.point);
  }
  let center = null;
  if (m.kind === 'arrow') { const t = m.pts[1]; const h3 = pick(r.left + t[0], r.top + t[1]); if (h3) { center = h3.point; m.tipPart = h3.part; } }
  if (!center && pts.length) { center = pts.reduce((a, b) => a.clone().add(b), new THREE.Vector3()).multiplyScalar(1 / pts.length); }
  m.points3d = pts.map(p => p.toArray()); m.center3d = center ? center.toArray() : null;
  renumber(); renderMarkTags(); updateComposer();
}
function renderMarkTags() {
  $$('.tag3d.mark').forEach(t => t.remove());
  for (const m of marks) {
    const d = document.createElement('div'); d.className = 'tag3d mark';
    const a = labelAt(m);
    const names = (m.parts || []).slice(0, 3).map(p => p.name);
    d.innerHTML = `<b style="color:${m.color}">${m.n}</b> ${names.length ? esc(names.join(' · ')) + ((m.parts.length > 3) ? ` +${m.parts.length - 3}` : '') : '<i>no part</i>'}`;
    d.style.left = a[0] + 'px'; d.style.top = (a[1] + (m.kind === 'circle' || m.kind === 'box' ? 0 : 6)) + 'px';
    d.style.transform = 'translate(0, -130%)';
    $('#tags').appendChild(d);
  }
}
function addPin(h) {
  const set = V.sets.get(V.shown); const r = set ? set.bbox.getSize(new THREE.Vector3()).length() : 100;
  const dot = new THREE.Mesh(new THREE.SphereGeometry(1, 16, 12), new THREE.MeshBasicMaterial({ color: 0xb9852c, depthTest: false }));
  dot.scale.setScalar(r * 0.005); dot.position.copy(h.world); dot.renderOrder = 12; overlay.add(dot);
  const pin = { part: h.part, point: h.point.toArray(), normal: h.normal ? h.normal.toArray() : null, note: '', dot, world: h.world.clone(), n: pins.length + 1 };
  pins.push(pin); placeTags(); need(); updateComposer();
  const note = prompt(`Note for pin ${pin.n} on '${h.part}' (optional):`, '');
  if (note === null) { pins.pop(); dot.removeFromParent(); } else pin.note = note.trim();
  placeTags(); updateComposer(); need();
}
// HTML tags that follow 3D points: measure readouts and pins
function placeTags() {
  const box = $('#tags');
  $$('.tag3d.meas, .tag3d.pin', box).forEach(t => t.remove());
  const r = vp.getBoundingClientRect();
  const put = (w, cls, html, onclick) => {
    const p = w.clone().project(camera); if (p.z > 1) return;
    const d = document.createElement('div'); d.className = 'tag3d ' + cls; d.innerHTML = html;
    d.style.left = ((p.x + 1) / 2 * r.width) + 'px'; d.style.top = ((1 - p.y) / 2 * r.height) + 'px';
    if (onclick) d.onclick = onclick; box.appendChild(d);
  };
  for (const m of meas.items) put(m.mid, 'meas', esc(m.text));
  for (const a of agentMarks.filter(a => a.until > Date.now())) put(a.world, 'pin agent', 'A · ' + esc(a.text));
  if (meas.hint) put(meas.hint.mid, 'meas', esc(meas.hint.text));
  for (const p of pins) put(p.world, 'pin', `${p.n} · ${esc(p.part)}${p.note ? ': ' + esc(p.note.slice(0, 40)) : ''}`, () => {
    const t = prompt(`Note for pin ${p.n}:`, p.note); if (t !== null) { p.note = t.trim(); placeTags(); updateComposer(); } });
}

// ------------------------------------------------------------------------------------------------ the composer: text, dictation, send
function updateComposer() {
  const has = marks.length || pins.length || $('#fb-text').value.trim() || composerAsked;
  const show = has || mode === 'draw' || mode === 'pin';
  $('#insp').style.bottom = show ? '190px' : '52px';
  $('#composer').classList.toggle('on', !!show);
  const lift = show ? Math.round(($('#composer').getBoundingClientRect().height || 150) / 2) : 0;
  if (lift !== composerLift && !marks.length && !pins.length) {   // (fixed while marks are drawn: they stay on their spot)
    const opening = lift > composerLift; composerLift = lift; applyViewOffset();
    if (opening && !fitsFreeArea()) fitView(true);       // (the model pushed under the composer or off the top: refit)
  }
  const chips = [];
  marks.forEach((m, i) => chips.push(`<span class="mchip"><i style="background:${m.color}"></i>${m.n} ${m.kind === 'lasso' ? 'circled' : m.kind}: <b>${(m.parts || []).slice(0, 2).map(p => esc(p.name) + (p.bought ? '<span class="refb" title="a bought part: a reference, the change goes around it">bought</span>' : '')).join(', ') || '-'}</b><span class="x" data-rm-mark="${i}" title="Remove">×</span></span>`));
  pins.forEach((p, i) => chips.push(`<span class="mchip"><i style="background:var(--accent)"></i>pin ${p.n}: <b>${esc(p.part)}</b>${p.note ? ' · ' + esc(p.note.slice(0, 24)) : ''}<span class="x" data-rm-pin="${i}" title="Remove">×</span></span>`));
  if (P.sel.size) chips.push(`<span class="mchip">selected: <b>${esc([...P.sel].slice(0, 3).join(', '))}${P.sel.size > 3 ? ' +' + (P.sel.size - 3) : ''}</b></span>`);
  if (marks.length && !inkShown) chips.push(`<span class="mchip" style="cursor:pointer" id="ret-view">marks are on another view: <b>return</b></span>`);
  $('#mchips').innerHTML = chips.join('');
  $('#mchips').style.display = chips.length ? 'flex' : 'none';
  const rv = $('#ret-view'); if (rv) rv.onclick = () => { setCam(marks.cam); inkVisible(true); };
  $('#btn-fb-ai').style.display = state.llm ? '' : 'none';
  renderAttach();
}
$('#fb-text').addEventListener('input', updateComposer);
$('#mchips').addEventListener('click', e => {
  const m = e.target.closest('[data-rm-mark]'), p = e.target.closest('[data-rm-pin]');
  if (m) { marks.splice(+m.dataset.rmMark, 1); if (!marks.length) marks.cam = null; renumber(); drawInk(); renderMarkTags(); updateComposer(); }
  if (p) { const [pin] = pins.splice(+p.dataset.rmPin, 1); pin.dot.removeFromParent(); pins.forEach((q, i) => q.n = i + 1); placeTags(); updateComposer(); need(); }
});
$('#fb-text').addEventListener('keydown', e => { if (e.key === 'Enter' && (e.ctrlKey || e.metaKey)) { e.preventDefault(); submitFeedback('agent'); } e.stopPropagation(); });
$('#btn-fb-send').onclick = () => submitFeedback('agent');
$('#btn-fb-ai').onclick = () => submitFeedback('ai');
$('#btn-fb-chat').onclick = async () => {
  openTab('chat');
  if (await sendChat($('#fb-text').value)) { composerAsked = false; $('#fb-text').value = ''; updateComposer(); }
};
$('#btn-fb-cancel').onclick = () => { composerAsked = false; $('#fb-text').value = ''; clearMarks(); select(null); setMode('orbit'); };
function snapshot(withInk) {
  renderer.render(scene, camera);                       // (read in the same task as the render: no preserveDrawingBuffer)
  const W = glc.width, H = glc.height, k = Math.min(1, 1600 / W);
  const c = document.createElement('canvas'); c.width = Math.round(W * k); c.height = Math.round(H * k);
  const x = c.getContext('2d');
  x.fillStyle = getComputedStyle(root).getPropertyValue('--vp').trim() || '#111'; x.fillRect(0, 0, c.width, c.height);
  x.drawImage(glc, 0, 0, c.width, c.height);
  if (withInk) {
    const s = c.width / Math.max(1, vp.clientWidth);
    for (const m of marks) drawMark(x, m, s);
    const r = vp.getBoundingClientRect();
    for (const p of pins) {                              // (pins drawn into the image too, numbered)
      const q = p.world.clone().project(camera); const px = (q.x + 1) / 2 * r.width * s, py = (1 - q.y) / 2 * r.height * s;
      x.fillStyle = '#ff7a3d'; x.beginPath(); x.arc(px, py - 14 * s, 10 * s, 0, 7); x.fill();
      x.beginPath(); x.moveTo(px - 5 * s, py - 7 * s); x.lineTo(px + 5 * s, py - 7 * s); x.lineTo(px, py); x.fill();
      x.fillStyle = '#fff'; x.font = `700 ${12 * s}px IBM Plex Sans, sans-serif`; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText(String(p.n), px, py - 13.5 * s);
    }
  }
  return c.toDataURL('image/png');
}
function paramFromText(text) {
  const m = /^\s*(?:set|make|change)?\s*(?:the\s+)?([A-Za-z_][\w ]{0,40}?)\s*(?:=|to|:|->)?\s*(-?\d+(?:\.\d+)?)\s*(mm|deg|°|g)?\s*\.?\s*$/i.exec(text);
  if (!m) return null;
  const want = m[1].trim().toLowerCase().replace(/\s+/g, '_'), words = m[1].toLowerCase().split(/\s+/).filter(w => w.length > 2 && !['the', 'and'].includes(w));
  const ps = state.params || [];
  let hit = ps.filter(p => p.name.toLowerCase() === want);
  if (!hit.length) hit = ps.filter(p => words.length && words.every(w => (p.comment || '').toLowerCase().includes(w) || p.name.toLowerCase().includes(w)));
  return hit.length === 1 ? { name: hit[0].name, value: +m[2], old: hit[0].value } : null;
}
function feedbackBody(text, apply) {                    // (what is on the view: marks, pins, selection, the camera, images)
  if (marks.length && marks.cam && !camSame(marks.cam)) { setCam(marks.cam); inkVisible(true); }
  const r = vp.getBoundingClientRect();
  return {
    text, apply, version: V.shown, camera: marks.cam || camState(), selected: [...P.sel],
    view: { width: r.width, height: r.height, section: section.on ? { axis: section.axis, t: section.t, flip: section.flip } : null,
      explode: explode.on ? explode.f : 0, hidden: [...P.hidden], isolate: P.isolate ? [...P.isolate] : null,
      pose: Object.fromEntries(Object.entries(pose).filter(([, v]) => v)) },
    marks: marks.map(m => ({ kind: m.kind, color: m.color, points2d: m.pts.map(p => [p[0] / r.width, p[1] / r.height]),
      parts: m.parts || [], points3d: m.points3d || [], center3d: m.center3d, note: m.note || '' })),
    pins: pins.map(p => ({ part: p.part, point: p.point, normal: p.normal, note: p.note })),
    image_marked: snapshot(true), image_clean: snapshot(false),
  };
}
async function submitFeedback(apply) {
  const text = $('#fb-text').value.trim();
  const quick = !marks.length && !pins.length && paramFromText(text);
  if (quick && apply === 'agent') {
    const r = await api('/api/params', { values: { [quick.name]: quick.value } });
    if (r.ok) {
      toast(`Applied as a parameter: <b>${esc(quick.name)}</b> ${fmt(quick.old, 2)} → ${fmt(quick.value, 2)} (no agent needed) · <a href="#" id="qp-undo">undo</a>`, 'ok', 8000);
      const u = $('#qp-undo'); if (u) u.onclick = ev => { ev.preventDefault(); api('/api/params', { values: { [quick.name]: quick.old } }); };
      composerAsked = false; $('#fb-text').value = ''; select(null); updateComposer(); follow = true; return;
    }
  }
  if (!text && !marks.length && !pins.length && !P.sel.size) {          // (never an empty bundle)
    toast('Nothing to send yet: describe the change below, or circle / pin the spot on the model (a click is enough).');
    $('#fb-text').focus(); $('#fb-text').classList.add('nudge'); setTimeout(() => $('#fb-text').classList.remove('nudge'), 1200); return;
  }
  const body = feedbackBody(text, apply);
  $('#btn-fb-send').disabled = true;
  const res = await api('/api/feedback', body);
  $('#btn-fb-send').disabled = false;
  if (!res.ok) { toast('Could not save the feedback: ' + esc(res.error), 'bad'); return; }
  toast(apply === 'ai' ? `<b>${res.id}</b> sent to the model: it is being applied.` : `<b>${res.id}</b> saved for the agent. It picks it up with <kbd>studio_view next</kbd>.`, 'ok');
  const scope = [...new Set([...body.marks.flatMap(m => m.parts.filter(q => q.share >= 0.1).map(q => q.name)), ...body.pins.map(q => q.part), ...body.selected])].filter(n => n && V.parts.has(n));
  if (scope.length && !P.hl) { highlight(scope, false); clearTimeout(sayHlT); sayHlT = setTimeout(() => { highlight(null, false); renderFindings(); }, 3000); }
  composerAsked = false; $('#fb-text').value = ''; clearMarks(); select(null); setMode('orbit');
  refreshState();
}
// ------------------------------------------------------------------------------------------------ the chat: Claude Code, headless
// Each message runs `claude -p` in the repo (one session, resumed), so the panel is a terminal session with the model in
// view: it answers, or edits the program and the viewer rebuilds. Marks, pins and the selection go with the message.
const chat = { msgs: [], busy: false, unseen: 0, toEnd: false, live: '', status: '', mode: 'terminal' };
try { chat.mode = localStorage.getItem('studio-chat-mode') || 'terminal'; } catch {}
function mdLite(t) {                                    // (escaped first: ``` blocks, `code`, **bold**, headings, line breaks)
  return String(t).split('```').map((seg, i) => i % 2 ? `<pre>${esc(seg.replace(/^[\w-]*\n/, ''))}</pre>`
    : esc(seg).replace(/`([^`\n]+)`/g, '<code>$1</code>').replace(/\*\*([^*\n]+)\*\*/g, '<b>$1</b>')
      .replace(/^#{1,4} (.*)$/gm, '<b>$1</b>').replace(/\n/g, '<br>')).join('');
}
function chatRow(m) {
  if (m.role === 'tool') return `<div class="cm tool"><span>›</span> ${esc(m.text)}</div>`;
  if (m.role === 'error') return `<div class="cm err">${esc(m.text)}</div>`;
  const parts = m.parts?.length ? `<div class="cparts">${m.parts.map(p => `<span>${esc(p)}</span>`).join('')}</div>` : '';
  return `<div class="cm ${m.role === 'user' ? 'me' : 'ai'}">${parts}${m.role === 'user' ? esc(m.text).replace(/\n/g, '<br>') : mdLite(m.text)}</div>`;
}
function renderChat() {
  const th = $('#cthread'), atEnd = th.scrollHeight - th.scrollTop - th.clientHeight < 60;
  const msgs = chat.msgs.filter(Boolean);
  const live = chat.busy && chat.live ? `<div class="cm ai live">${mdLite(chat.live)}<span class="caret"></span></div>` : '';
  const stat = chat.busy ? `<div class="cstatus"><span class="glyph">✻</span><span class="shim">${esc(chat.status || 'Thinking')}...</span></div>` : '';
  th.innerHTML = msgs.length ? msgs.map(chatRow).join('') + live + stat
    : `<div class="cempty"><b>Chat with Claude</b>The same as typing in a Claude Code terminal, with the model in view. Ask how
       something works, or say what to change: Claude edits the program and the view rebuilds. Circle or pin a spot first
       to point at it.</div>`;
  if (atEnd || chat.toEnd) th.scrollTop = th.scrollHeight;
  chat.toEnd = false;
  $('#chat-stop').style.display = chat.busy ? '' : 'none';
  $('#chat-send').disabled = chat.busy;
  $('#chat-stat').textContent = '';
  const seg = $('#chat-mode'); seg.style.display = chat.terminal ? '' : 'none';
  $$('#chat-mode button').forEach(b => b.classList.toggle('on', b.dataset.m === chat.mode));
  const b = $('#b-chat'); b.style.display = chat.unseen ? '' : 'none'; b.textContent = chat.unseen;
  renderAttach();
}
function renderAttach() {
  const n = marks.length + pins.length, s = P.sel.size, el = $('#cattach');
  el.textContent = n || s ? `Sent with it: ${[n && `${n} mark${n > 1 ? 's' : ''}`, s && `${s} selected`].filter(Boolean).join(', ')}` : '';
  el.style.display = n || s ? '' : 'none';
}
async function sendChat(text) {
  text = text.trim();
  const withView = marks.length || pins.length || P.sel.size;
  if (!text && !withView) { $('#chat-text').focus(); return false; }
  if (state.chat && !state.chat.available) { toast('The <kbd>claude</kbd> command is not installed here: install Claude Code for the chat.', 'bad'); return false; }
  const body = withView ? feedbackBody(text, 'chat') : { text };
  body.mode = chat.mode;
  chat.live = ''; chat.status = chat.mode === 'terminal' && chat.terminal ? 'Sending to your terminal session' : 'Thinking';
  chat.busy = true; chat.toEnd = true; renderChat();
  const r = await api('/api/chat', body);
  if (!r.ok) { chat.busy = false; renderChat(); toast(esc(r.error || 'could not send'), 'bad'); return false; }
  if (r.to === 'terminal') { chat.terminal = true; renderChat(); }
  if (withView) { clearMarks(); select(null); setMode('orbit'); }
  return true;
}
$('#chat-send').onclick = async () => { if (await sendChat($('#chat-text').value)) $('#chat-text').value = ''; };
$('#chat-text').addEventListener('keydown', e => {
  e.stopPropagation();                                  // (typing is not a shortcut)
  if (e.key === 'Enter' && !e.shiftKey && !e.isComposing) { e.preventDefault(); $('#chat-send').click(); }
});
$('#chat-stop').onclick = () => api('/api/chat/stop', {});
$('#chat-mode').onclick = e => { const b = e.target.closest('button'); if (!b) return; chat.mode = b.dataset.m;
  try { localStorage.setItem('studio-chat-mode', chat.mode); } catch {} renderChat(); };
$('#chat-clear').onclick = () => { if (!chat.msgs.length || confirm('Start a new chat? Claude forgets this conversation (the design is unchanged).')) api('/api/chat/clear', {}); };

// dictation (the browser's speech recognition, where it has one)
const SR = window.SpeechRecognition || window.webkitSpeechRecognition;
let rec = null;
if (!SR) $('#btn-mic').style.display = 'none';
$('#btn-mic').onclick = () => {
  if (rec) { rec.stop(); return; }
  rec = new SR(); rec.continuous = true; rec.interimResults = true; rec.lang = navigator.language || 'en-US';
  const base = $('#fb-text').value;
  rec.onresult = e => { let t = ''; for (const r of e.results) t += r[0].transcript; $('#fb-text').value = (base ? base + ' ' : '') + t; updateComposer(); };
  rec.onend = () => { rec = null; $('#btn-mic').classList.remove('rec'); };
  rec.onerror = e => toast('Dictation: ' + esc(e.error), 'bad');
  rec.start(); $('#btn-mic').classList.add('rec');
};

// ------------------------------------------------------------------------------------------------ the right panel
$$('#tabs .tab[data-p]').forEach(t => t.onclick = () => openTab(t.dataset.p));
$('#more-btn').onclick = e => { e.stopPropagation(); $('#more').classList.toggle('open'); };
document.addEventListener('click', e => { if (!e.target.closest('#more')) $('#more').classList.remove('open'); });
function openTab(p) {
  const inMore = !!$(`#more .mlist .tab[data-p="${p}"]`); $('#more').classList.remove('open'); $('#more-btn').classList.toggle('on', inMore);
  $('#more-btn').firstChild.textContent = inMore ? $(`#more .mlist .tab[data-p="${p}"]`).firstChild.textContent.trim() + ' ' : 'More '; if (p === 'chat') { chat.unseen = 0; setTimeout(renderChat, 0); } $$('#tabs .tab[data-p]').forEach(x => x.classList.toggle('on', x.dataset.p === p)); $$('.pane').forEach(x => x.classList.toggle('on', x.id === 'p-' + p)); }
function currentInfo() { return infoCache.get(V.shown); }
const infoCache = new Map();
const provisional = new Map();                          // (v -> the findings so far, while its checks run)
async function versionInfo(n, fresh = false) {
  if (!fresh && infoCache.has(n)) return infoCache.get(n);
  const i = await api(`/api/version/${n}`); if (i && !i.error) infoCache.set(n, i); return i;
}
function partNameRegex() {
  const names = [...V.parts.keys()].sort((a, b) => b.length - a.length);
  if (!names.length) return null;
  return new RegExp(`'(${names.map(n => n.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')).join('|')})'`, 'g');
}
// a finding naming no part but a parameter ("Precision of PITCH: ..."): the parts that parameter moves (measured)
function partsViaParams(text) {
  const mv = paramMoves(); if (!mv) return { ps: [], via: [] };
  const via = [...new Set([...text.matchAll(/\b([A-Z][A-Z0-9_]{1,40})\b/g)].map(m => m[1]))].filter(n => mv[n]?.length).slice(0, 3);
  return { ps: [...new Set(via.flatMap(n => mv[n]))].filter(n => V.parts.has(n)), via };
}
function partsIn(text, re) { if (!re) return []; const out = new Set(); for (const m of text.matchAll(re)) out.add(m[1]); return [...out]; }
const KINDS = [[/intersect|overlap/i, 'Interference'], [/not fastened|fasten/i, 'Fastening'], [/float/i, 'Floating part'],
  [/near miss|passes .* mm from/i, 'Near miss'], [/collision|hits/i, 'Collision'], [/solids?\b.*one solid|separate solids/i, 'Solids'],
  [/print|overhang|bed/i, 'Printability'], [/stress|margin|FEA|deflect/i, 'Strength'], [/torque|actuator|stall/i, 'Actuator'],
  [/screw|bolt/i, 'Fasteners'], [/joint/i, 'Joints'], [/flush|radius|seam|scoop|plate/i, 'Form']];
function findingKey(t) { return String(t).replace(/-?\d+(\.\d+)?/g, '#').replace(/\s+/g, ' ').trim().slice(0, 160); }
function findingTitle(t) {
  // the first sentence, without the "Kind:" lead the card's label already shows (and without "[5 alike]")
  let s = String(t).replace(/^\[\d+ alike\]\s*/, '');
  const lead = /^([A-Z][A-Za-z0-9 /'()_-]{2,38}?):\s+/.exec(s);
  if (lead && !/'/.test(lead[1])) s = s.slice(lead[0].length);
  const m = /^(.{16,170}?)(?:[.;](?:\s|$)|:\s)/.exec(s);
  let title = (m ? m[1] : s).trim();
  if (title.length > 170) title = title.slice(0, 168) + '...';
  return title.charAt(0).toUpperCase() + title.slice(1);
}
function kindOf(t) {
  const s = t.replace(/^\[\d+ alike\]\s*/, '');
  const m = /^([A-Z][A-Za-z0-9 /()_-]{2,38}?):\s/.exec(s) || /^([A-Z][A-Za-z0-9 /'()_-]{2,38}?)( at | of )/.exec(s);
  if (m && !/^Parts?\b/.test(m[1])) return (/^\[(\d+) alike\]/.exec(t) ? /^\[(\d+) alike\]/.exec(t)[1] + ' x ' : '') + m[1];
  const k = KINDS.find(([re]) => re.test(s)); return k ? k[1] : '';
}
function renderChatNext() {                              // the design's "What next", top three, above the chat box
  const el = $('#chat-next'), nxt = currentInfo()?.summary?.improve || [];
  el.hidden = !nxt.length; if (!nxt.length) { el.innerHTML = ''; return; }
  el.innerHTML = `<div class="h">What next${nxt.length > 3 ? `<a data-all>all ${nxt.length}</a>` : ''}</div>` +
    nxt.slice(0, 3).map((x, i) => `<button class="nx" data-i="${i}" title="${esc(x.why || '')}">${esc(x.what)} <span>&rarr; ask Claude</span></button>`).join('');
}
$('#chat-next').onclick = e => {
  if (e.target.closest('[data-all]')) { openTab('find'); return; }
  const b = e.target.closest('.nx'); if (!b) return;
  const x = (currentInfo()?.summary?.improve || [])[+b.dataset.i]; if (!x) return;
  sendChat(`Next improvement: ${x.what}${x.why ? ` (${x.why})` : ''}${x.parts?.length ? `. Parts: ${x.parts.join(', ')}` : ''}`);
};
function renderFindings() {
  renderChatNext();
  const info = currentInfo() || (state.current == null && state.versions?.at(-1)?.status === 'error' ? state.failed : null), el = $('#p-find');
  const s = info?.summary, m = info || {};
  const busy = state.busy && (state.busy.n === V.shown || !info?.summary);
  if (!info) { el.innerHTML = '<div class="empty"><b>No build yet</b>The first build is on its way.</div>'; $('#b-find').textContent = '-'; return; }
  const re = partNameRegex();
  const prevS = infoCache.get(prevVersionOf(m.n))?.summary;
  const prevKeys = new Set([...(prevS?.feedback || []), ...(prevS?.advisory || [])].map(findingKey));
  const card = (t, cls) => {
    let ps = partsIn(t, re), via = [];
    if (!ps.length) ({ ps, via } = partsViaParams(t));
    const title = findingTitle(t);
    const at = t.indexOf(title.slice(1, 40)), rest = at >= 0 ? t.slice(at - 1 + title.length).replace(/^[\s.:;-]+/, '') : t;
    const fmtq = x => esc(x).replace(/&#39;|'/g, "'").replace(re || /$^/, (a, n) => `<q>${esc(n)}</q>`);
    const isNew = prevS && !prevKeys.has(findingKey(t));
    const on = P.hl && JSON.stringify(P.hl) === JSON.stringify(ps);
    return `<div class="find ${cls}${on ? ' on' : ''}" data-parts="${esc(JSON.stringify(ps))}" data-text="${esc(t)}"><div class="k">${esc(kindOf(t))}${isNew ? '<span class="newb">new</span>' : ''}</div>
      <div class="t">${fmtq(title)}</div>
      ${ps.length ? `<div class="ps">${via.length ? `<span class="via" title="this finding names no part: these are the parts its parameter moves (each parameter nudged, the parts compared)">what ${esc(via.join(', '))} moves:</span>` : ''}${ps.slice(0, 8).map((p, i) => `<span class="pill" ${on ? `style="border-color:${HL_COLORS[i % HL_COLORS.length]};color:${HL_COLORS[i % HL_COLORS.length]}"` : ''}>${esc(p)}</span>`).join('')}${ps.length > 8 ? `<span class="pill">+${ps.length - 8}</span>` : ''}</div>` : ''}
      <div class="fa">${rest ? `<details><summary>details</summary><div class="t2">${fmtq(rest)}</div></details>` : '<span></span>'}<button class="btn sm fix" title="Put this finding and its parts in the composer">Fix this</button></div></div>`;
  };
  let h = '';
  if (m.status === 'error' && !s) {
    h += `<div class="verdict"><div class="big"><span class="d" style="background:var(--bad)"></span>Build failed</div><div class="meta">${esc(m.error || '')}</div></div>`;
    if (m.traceback) h += `<pre class="code">${esc(m.traceback.slice(-3000))}</pre>`;
  } else if (!s && state.checks === false && !['error', 'superseded'].includes(m.status)) {
    h += `<div class="verdict"><div class="big"><span class="d" style="background:var(--fg3)"></span>Checks off</div><div class="meta">${vname(m.n)} · geometry in ${fmt(m.seconds?.geometry)} s</div>
      <div class="next">This viewer runs with --no-checks: geometry only. <kbd>python -m cad_bench.agent_build</kbd> checks it, or restart the viewer without the flag.</div></div>`;
  } else if (!s && provisional.get(m.n) && m.status !== 'superseded') {
    const pv = provisional.get(m.n), fb = pv.feedback || [], adv = pv.advisory || [];
    h += `<div class="verdict"><div class="big"><span class="d" style="background:var(--accent)"></span>Checking... ${fb.length ? fb.length + ' so far' : 'nothing yet'}</div>
      <div class="meta">${vname(m.n)} · after ${esc(pv.step || '')} · ${pv.total ? `${Math.min(pv.steps, pv.total)} of ${pv.total} checks` : `${pv.steps} check steps`} done${pv.cachedN ? ` (${pv.cachedN} already known)` : ''}</div><div class="next">Findings appear as each check ends; the verdict follows.</div></div>`;
    if (fb.length) h += `<div class="sec">Blocking (so far)</div>` + fb.map(t => card(t, '')).join('');
    for (const pr of pv.prelim || []) {                  // (first coarse answers; the exact pass decides)
      const rows = (pr.pairs || []).map(q => [q.a, q.b]).concat((pr.parts || []).map(n => [n]));
      if (rows.length) h += `<div class="sec">Preliminary: ${esc(pr.check)}${pr.certain ? '' : ' (may change)'}</div>` + rows.slice(0, 12).map(ps =>
        `<div class="find note" data-parts="${esc(JSON.stringify(ps))}" data-text=""><div class="k">${esc(pr.check)} · broad phase</div><div class="t">${ps.map(n => `<q>${esc(n)}</q>`).join(' and ')}${ps.length > 1 ? ' may overlap' : ''}</div></div>`).join('');
    }
    if (adv.length) h += `<div class="sec">Advisory (so far)</div>` + adv.map(t => card(typeof t === 'string' ? t : JSON.stringify(t), 'adv')).join('');
    if (pv.prev?.size) h += `<div class="sec">Re-checking (the last round's answer meanwhile)</div>` + [...pv.prev.values()].map(q =>
      `<div class="find note"><div class="k">${esc(q.step)}</div><div class="t">last round: ${q.n_feedback == null ? 'answered' : q.n_feedback ? `${q.n_feedback} finding${q.n_feedback > 1 ? 's' : ''}` : 'clean'} · re-checking</div></div>`).join('');
  } else if (!s) {
    h += `<div class="verdict"><div class="big"><span class="d" style="background:var(--accent)"></span>${m.status === 'superseded' ? 'Superseded by a newer build' : m.status === 'interrupted' ? 'Interrupted' : 'Checking...'}</div><div class="meta">${vname(m.n)} · geometry in ${fmt(m.seconds?.geometry)} s</div><div class="next">${m.status === 'superseded' ? 'A newer build replaced this one before its checks finished.' : m.status === 'interrupted' ? 'The viewer stopped before its checks finished: press Rebuild.' : 'The geometry is shown; the checks are running (' + esc(state.tier) + ' tier).'}</div></div>`;
  } else {
    const fb = s.feedback || [], adv = s.advisory || [];
    const ok = s.ok && !fb.length;
    const col = !s.ok ? 'var(--bad)' : fb.length ? 'var(--bad)' : adv.length ? 'var(--warn)' : 'var(--ok)';
    const title = !s.ok ? 'Build failed' : fb.length ? `${fb.length} finding${fb.length > 1 ? 's' : ''} to fix` : 'Checks clean';
    const mass = s.mass?.total_g ?? s.mass?.mass_g;
    h += `<div class="verdict ${!s.ok || fb.length ? 'is-bad' : adv.length ? 'is-warn' : 'is-ok'}"><div class="vk">Verdict</div><div class="big"><span class="d" style="background:${col}"></span>${title}</div>
      <div class="meta">${vname(m.n)} · ${esc(s.tier || m.tier || '')} tier${s.timings ? ' · ' + fmt(Object.values(s.timings).reduce((a, b) => a + (+b || 0), 0)) + ' s' : ''}${mass ? ' · ' + fmt(mass, 0) + ' g' : ''}${(s.plan?.intent || []).length ? ' · ' + esc(s.plan.intent.join(', ')) : ''}</div>
      ${s.next ? `<div class="next">${esc(s.next)}</div>` : ''}${busy ? '<div class="next" style="color:var(--accent)">A newer build is running.</div>' : ''}</div>`;
    if (!s.ok) h += `<pre class="code">${esc(s.error || '')}\n${esc((s.traceback || '').slice(-3000))}</pre>`;
    const nxt = s.improve || [];                         // what to improve next: the design's IMPROVE, then stand-ins left
    if (nxt.length) h += `<div class="sec">What next <span style="font-weight:400;color:var(--fg3)">· pick one to ask Claude for it</span></div>` + nxt.map((x, i) =>
      `<div class="find note imp" data-i="${i}" data-parts="${esc(JSON.stringify(x.parts || []))}" data-text=""><div class="t">${esc(x.what)}</div>
        ${x.why ? `<div class="t2" style="color:var(--fg2);font-size:12px;margin-top:2px">${esc(x.why)}</div>` : ''}
        <div class="fa"><span></span><button class="btn sm doimp" title="Send this to Claude as the next change">Do this</button></div></div>`).join('');
    if (prevS) {
      const now = new Set([...fb, ...adv].map(t => findingKey(String(t))));
      const fixed = [...(prevS.feedback || [])].filter(t => !now.has(findingKey(t)));
      const nNew = [...fb].filter(t => !prevKeys.has(findingKey(t))).length;
      h += `<div class="delta">Against ${vname(prevVersionOf(m.n))}: <b class="dn">${nNew} new</b> · <b class="df">${fixed.length} fixed</b> · ${fb.length - nNew} unchanged</div>`;
      if (fixed.length) h += `<details class="fixedl"><summary>${fixed.length} fixed since ${vname(prevVersionOf(m.n))}</summary>${fixed.map(t => `<div class="fx">${esc(findingTitle(t))}</div>`).join('')}</details>`;
    }
    if (fb.length) h += `<div class="sec">Blocking</div>` + fb.map(t => card(t, '')).join('');
    if (adv.length) h += `<div class="sec">Advisory (not blocking for this intent)</div>` + adv.map(t => card(typeof t === 'string' ? t : JSON.stringify(t), 'adv')).join('');
    const imp = s.imported_notes || [];
    if (imp.length) h += `<div class="sec">On imported parts</div>` + imp.map(t => card(typeof t === 'string' ? t : JSON.stringify(t), 'note')).join('');
    const un = s.plan?.unchecked;
    const unl = un ? Object.entries(un).filter(([k]) => k !== '_') : [];
    if (unl.length) h += `<details class="unchk"><summary>${unl.length} check${unl.length > 1 ? 's' : ''} did not apply (nothing declared for them) <span>${esc(unl.map(([k]) => k).join(', '))}</span></summary>` +
      unl.map(([k, v]) => `<div class="find note"><div class="k">${esc(k)}</div><div class="t">${esc(v)}</div></div>`).join('') + `</details>`;
    if (ok && !un) h += `<div class="empty"><b>Nothing to fix</b>Zero feedback is not done: review the views against the brief.</div>`;
    if (s.check_seconds) h += `<div class="sec">Seconds per check</div><div class="kv">${Object.entries(s.check_seconds).slice(0, 10).map(([k, v]) => `<div>${esc(k)}</div><div>${fmt(v)}</div>`).join('')}</div>`;
  }
  el.innerHTML = h;
  const nb = s ? (s.feedback || []).length : null;
  $('#b-find').textContent = nb == null ? (m.status === 'error' ? '!' : state.checks === false ? 'off' : '…') : nb;
  $('#b-find').className = 'badge ' + (nb ? 'bad' : nb === 0 ? 'ok' : (m.status === 'error' ? 'bad' : ''));
}
$('#p-find').onclick = e => {
  if (e.target.closest('summary, details')) return;
  const di = e.target.closest('.doimp');
  if (di) {                                              // (a "What next" item: sent to Claude as the next change)
    const x = (currentInfo()?.summary?.improve || [])[+di.closest('.imp').dataset.i]; if (!x) return;
    openTab('chat'); sendChat(`Next improvement: ${x.what}${x.why ? ` (${x.why})` : ''}${x.parts?.length ? `. Parts: ${x.parts.join(', ')}` : ''}`);
    return;
  }
  const f = e.target.closest('.find'); if (!f || !f.dataset.parts) return;
  if (e.target.closest('.fix')) {                        // (the finding and its parts into the composer)
    const ps = JSON.parse(f.dataset.parts); P.sel = new Set(ps.filter(n => V.parts.has(n))); applyPartStates(); showSelInfo();
    composerAsked = true; $('#fb-text').value = `Fix this finding: ${f.dataset.text}`; updateComposer(); $('#fb-text').focus();
    highlight(ps); return;
  }
  const ps = JSON.parse(f.dataset.parts);
  const was = f.classList.contains('on');
  $$('.find.on').forEach(x => x.classList.remove('on'));
  if (was || !ps.length) { highlight(null); if (!ps.length && !was) toast('This finding names no part.'); return; }
  highlight(ps); renderFindings();
};
// parameters
let paramT = 0;
function paramMoves() { return currentInfo()?.param_parts?.moves || null; }
function renderParams() {
  renderPose(); renderFinishes();
  const el = $('#param-box'), ps = state.params || [];
  const mv = paramMoves(), mvSig = mv ? JSON.stringify(mv).length + ':' + Object.keys(mv).length : '';
  if (el.dataset.mv !== mvSig) { el.dataset.mv = mvSig; el.innerHTML = ''; }       // (the parts map arrived: re-render)
  $('#b-params').textContent = ps.length;
  if (!ps.length) { el.innerHTML = '<div class="empty"><b>No parameters</b>Top-level UPPER_CASE numbers in the program become sliders here.</div>'; return; }
  const old = new Map($$('.param', el).map(p => [p.dataset.n, p]));
  if (!ps.length) { el.innerHTML = ''; }
  if (old.size === ps.length && ps.every(p => old.has(p.name))) {              // (same set: update values in place, no flicker)
    for (const p of ps) { const r = old.get(p.name); if (!r.classList.contains('dirty') && document.activeElement?.closest('.param') !== r) { r.querySelector('input[type=number]').value = p.value; r.querySelector('input[type=range]').value = p.value; } }
    return;
  }
  // groups: the name's first word when two or more share it (BASE_T, BASE_W -> "BASE"), the rest under "General"
  const pre = n => n.split('_')[0], count = {};
  for (const p of ps) count[pre(p.name)] = (count[pre(p.name)] || 0) + 1;
  const groups = new Map();
  for (const p of ps) { const g = count[pre(p.name)] > 1 && pre(p.name).length > 1 ? pre(p.name) : 'General'; if (!groups.has(g)) groups.set(g, []); groups.get(g).push(p); }
  const unitOf = c => { const m = /(?:^|[\s(,:])(mm|deg|°|kg|N ?m|mAh|rpm|%)(?=$|[\s,;:).])/.exec(c || ''); return m ? m[1].replace('°', 'deg') : ''; };
  const perLine = {}; for (const p of ps) perLine[p.line] = (perLine[p.line] || 0) + 1;   // (names sharing one comment)
  const label = c => { const t = (c || '').replace(/^\s*(mm|deg)\s*[:,]\s*/i, '').split(/[;(]/)[0].trim(); const u = t.charAt(0).toUpperCase() + t.slice(1); return u.length > 64 ? u.slice(0, 62) + '...' : u; };
  // names sharing a line ("A, B, C = ...  # width, length, thickness"): each its own piece of the comment when they count the same
  const lineIdx = {}, seen = {};
  for (const p of ps) { lineIdx[p.name] = seen[p.line] = (seen[p.line] ?? -1) + 1; }
  const UNIT_RE = /^(mm|deg|kg|g|N|N ?m|Nm|s|ms|%|rpm|mAh|V|A|W|Hz)$/;
  const unitPiece = p => {                                // ("# kg, N, kg": the pieces are the units)
    if (perLine[p.line] < 2) return '';
    const a = (p.comment || '').replace(/\([^)]*\)/g, '').split(';')[0].split(/\s*,\s*/).map(x => x.trim()).filter(Boolean);
    const t = a.length === perLine[p.line] ? a[lineIdx[p.name]] : '';
    return UNIT_RE.test(t) ? t.replace(/ /g, '') : '';
  };
  const pieceOf = p => {
    const c = (p.comment || '').replace(/\([^)]*\)/g, '').replace(/^\s*(mm|deg)\s*[:,]\s*/i, '').split(';')[0].trim(), n = perLine[p.line];
    for (const re of [/\s*,\s*/, /\s*[,/]\s*/]) { const a = c.split(re).filter(Boolean); if (a.length === n) { const t = a[lineIdx[p.name]]; if (UNIT_RE.test(t)) return ''; const u = t.charAt(0).toUpperCase() + t.slice(1); return u.length > 64 ? u.slice(0, 62) + '...' : u; } }
    return '';
  };
  // (what only the checks read - a test load, a density - and what changes no geometry: folded away at the bottom)
  const side = p => (mv && mv[p.name] && !mv[p.name].length) || /^(N|kg|g|g\/cm3|kg\/m3|N ?m|Nm|W|V|A)$/.test(unitOf(p.comment) || unitPiece(p) || (p.comment || '').trim());
  const main = new Map(), other = [];
  for (const [g, list] of groups) for (const p of list) (side(p) ? other : (main.get(g) || main.set(g, []).get(g))).push(p);
  const row = p => {
    const lo = Math.min(p.min, p.value), hi = Math.max(p.max, p.value), lb = (perLine[p.line] > 1 ? pieceOf(p) : label(p.comment)) || prettyParam(p.name);
    const u = unitPiece(p) || (perLine[p.line] > 1 && unitPiece(ps.find(q => q.line === p.line)) ? '' : unitOf(p.comment)) || (/(^|_)(T|W|D|R|H|L|X\d?|Y\d?|Z\d?|LEN|THK|DIA|RAD|GAP|WALL|PITCH_MM)$/.test(p.name) && !p.motion ? 'mm' : '');
    const moves = mv ? mv[p.name] : undefined;
    const tip = `${p.name}${p.comment ? ' - ' + p.comment : ''}${moves?.length ? '\nChanges: ' + moves.map(pretty).join(', ') : ''}`;
    return `<div class="param" data-n="${esc(p.name)}"><div class="top"><span class="pl" title="${esc(tip)}">${esc(cap1(lb))}</span>${p.motion ? '<span class="pill" title="This one is animated: the Motion player sweeps it">animated</span>' : ''}<input type="number" step="${p.step}" value="${p.value}"><span class="un">${esc(u)}</span></div>
      <input type="range" min="${lo}" max="${hi}" step="${p.step}" value="${p.value}"><div class="cm"><span>${+lo.toFixed(3)}</span><span>${+hi.toFixed(3)}</span></div></div>`;
  };
  const gname = g => g === 'General' ? 'General' : prettyParam(g);
  el.innerHTML = `<div class="help" style="margin-bottom:6px">Drag a slider or type a number: the design rebuilds in a couple of seconds. Point at one to light up the parts it changes. Undo puts it back.</div>` +
    [...main].map(([g, list]) => `<details class="pgroup" open><summary>${esc(main.size > 1 ? gname(g) : 'Sizes')} <span class="n">${list.length}</span></summary>${list.map(row).join('')}</details>`).join('') +
    (other.length ? `<details class="pgroup"><summary>Used only by the checks <span class="n">${other.length}</span></summary><div class="help">Loads, densities and settings that change no shape: the strength and weight checks read them.</div>${other.map(row).join('')}</details>` : '');
}
// a parameter's row hovered: the parts it moves light up (measured: each parameter nudged, the parts compared)
let paramHover = false;
$('#p-params').addEventListener('mouseover', e => {
  if (e.buttons) return;                                 // (a slider held: the preview shows on the model as it is)
  const r = e.target.closest('#param-box .param'); const mv = paramMoves(); if (!r || !mv) return;
  const ps = (mv[r.dataset.n] || []).filter(n => V.parts.has(n));
  if (P.hl && !paramHover) return;                       // (a finding's highlight stays)
  paramHover = true; highlight(ps.length ? ps : null, false);
});
$('#p-params').addEventListener('mouseleave', () => { if (paramHover) { paramHover = false; highlight(null, false); } });
$('#p-params').addEventListener('pointerdown', e => { if (e.target.type === 'range' && paramHover) { paramHover = false; highlight(null, false); } });
$('#p-params').addEventListener('change', e => { if (e.target.type === 'range') e.target.blur(); });   // (shortcuts work again)
$('#p-params').addEventListener('input', e => {
  const row = e.target.closest('.param'); if (!row || row.classList.contains('jrow')) return;
  const v = +e.target.value; row.classList.add('dirty');
  if (e.target.type === 'range') row.querySelector('input[type=number]').value = v; else row.querySelector('input[type=range]').value = v;
  pv.target.set(row.dataset.n, { v, on: V.shown }); applyTransforms();   // (on: the version it is previewed on)
  clearTimeout(paramT);
  paramT = setTimeout(() => sendParams(), e.target.type === 'range' ? 260 : 650);
});
// one parameter build in flight: while it runs, a newer value waits (the latest wins) and goes when its geometry is
// shown, so a drag shows a run of real results instead of a pile of builds stopped half way
const paramFlight = { v: null, queued: false, t: 0 };
async function sendParams() {
  if (paramFlight.v != null && Date.now() - paramFlight.t < 20000) { paramFlight.queued = true; return; }
  const vals = {};
  $$('#p-params .param.dirty').forEach(r => { vals[r.dataset.n] = +r.querySelector('input[type=number]').value; });
  if (!Object.keys(vals).length) return;
  paramFlight.queued = false; paramFlight.t = Date.now();
  const sent = new Map($$('#p-params .param.dirty').map(r => [r, r.querySelector('input[type=number]').value]));
  const res = await api('/api/params', { values: vals });
  for (const [r, val] of sent) if (r.querySelector('input[type=number]').value === val) r.classList.remove('dirty');
  if (!res.ok) { paramFlight.v = null; toast('Parameter: ' + esc(res.error), 'bad'); return; }
  paramFlight.v = res.v; follow = true;
}
function paramLanded(v) {                                  // (its geometry is shown, or it failed: the next may go)
  if (paramFlight.v == null || v < paramFlight.v) return;
  paramFlight.v = null;
  if (paramFlight.queued) sendParams();
}
// images
// a studio render of the view on screen (session 3's previewer: the final render's materials and lights, a preview's
// size): the camera's direction, field of view and the hidden parts sent; the image lands at the top of Views
const lookBusy = new Map();                              // version -> started (ms)
async function requestLook() {
  const n = V.shown; if (n == null) return;
  const dir = camera.position.clone().sub(controls.target).normalize().toArray();
  const el = renderer.domElement, hide = [...V.parts.keys()].filter(k => P.hidden.has(k) || (P.isolate && !P.isolate.has(k)));
  const r = await api('/api/look', { v: n, dir, fov: camera.fov, aspect: el.clientWidth / Math.max(1, el.clientHeight), hide });
  if (!r.ok) { toast('Studio render: ' + esc(r.error || 'failed'), 'bad'); return; }
  lookBusy.set(n, Date.now()); renderImages();
}
function lookBlock(info) {
  const looks = info?.looks || [], busy = lookBusy.has(info?.n), last = looks[looks.length - 1];
  return `<div class="lookb"><div class="lh"><span class="sec" style="margin:0">Studio render</span>
      <button class="btn sm" id="btn-look" ${busy ? 'disabled' : ''} title="Render the view on screen with the final render's materials and lights (a preview's size; the program runs once)">${busy ? 'Rendering this view...' : 'Render this view'}</button></div>
    ${last ? `<div class="imgc" data-src="/files/${esc(last)}"><img src="/files/${esc(last)}"><div class="cap"><span>Studio look${looks.length > 1 ? ` · ${looks.length}` : ''}</span><span>${vname(info.n)}</span></div></div>`
      : `<div class="help">The view on screen, rendered in the studio look in a few seconds (the hidden parts left out). Click it to draw on it.</div>`}</div>`;
}
$('#p-imgs').addEventListener('click', e => { if (e.target.closest('#btn-look')) { e.stopPropagation(); requestLook(); } }, true);
// how to make it: a drawing viewer. The sheet on show fills the page (wheel or pinch to zoom about the pointer, drag to
// pan, double-click to zoom in, F to fit, arrow keys for the next sheet); a strip of every sheet along the bottom, the
// parts list first (what to cut, what to buy; a row goes to its part's sheet)
const mm = v => (Math.round(v * 2) / 2).toString();
const bpage = { open: false, i: 0, z: null };
const blank = x => (x.size || []).slice().sort((a, c) => c - a).map(mm).join(' × ');
function buildPage() {
  const el = $('#bpage'); el.classList.toggle('on', bpage.open); if (!bpage.open) return;
  const info = currentInfo(), b = info?.build_sheet, title = esc(state.title || 'This design');
  const wait = msg => { el.innerHTML = `<div class="bp-make">${msg}</div>`; bpage.key = null; };
  // (a change made - a slider, the chat: the sheets on show stay, marked out of date, until the new ones are drawn)
  const stale = t => { if (!bpage.key) return false; $('#bp-stale').innerHTML = t; $('#bp-stale').hidden = !t; return true; };
  if (info?.status === 'error') return stale(`${vname(info.n)} did not build: these drawings are for ${bpage.vn}`) || wait(`<b>It did not build</b><p>The drawings are made from a finished model.</p>`);
  if (!info || (info.status !== 'done' && !info.geom)) return stale(`<span class="sp"></span>Out of date: rebuilding the model for your change`) || wait(`<b>Building...</b><p>The drawings are made from a finished model.</p>`);
  if (bpage.failed?.has(info.n)) return stale(`The drawings for ${vname(info.n)} could not be made: these are for ${bpage.vn}`) || wait(`<b>The drawings could not be made</b><p>Ask in the chat to look at why.</p>`);
  if (!b.pdf) {                                          // (made when this page is first opened for a version)
    if (!b.busy && !bpage.asked?.has(info.n)) { (bpage.asked ||= new Set()).add(info.n); api('/api/drawings', { v: info.n }); }
    return stale(`<span class="sp"></span>Out of date: redrawing for ${vname(info.n)}, about half a minute`) || wait(`<div class="sp"></div><p>Drawing every part: what to cut, what to buy and a dimensioned sheet for each. Usually under a minute.</p>`);
  }
  const sheets = b.sheets.filter(x => x.png), key = b.pdf;
  const pages = [{ list: true, cap: 'Parts list' }, ...sheets.map(x => ({ ...x, cap: x.kind === 'assembly' ? 'Assembly' : sheetName(x.name, x.qty), src: '/files/' + (x.svg || x.png) }))];
  if (bpage.key !== key) {                               // (a new set of sheets: the page built once, then only the sheet changes)
    bpage.key = key; bpage.vn = vname(info.n); bpage.pages = pages; bpage.i = Math.min(bpage.i, pages.length - 1);
    const strip = pages.map((pg, i) => `<button class="bp-th" data-i="${i}">${pg.list ? '<div class="bp-listicon">Cut<br>Buy</div>' : `<img loading="lazy" src="/files/${esc(pg.png)}">`}
      <span>${esc(pg.cap)}${pg.qty > 1 ? ` ×${pg.qty}` : ''}</span></button>`).join('');
    el.innerHTML = `<div class="bp-bar"><b>${title}</b><span class="bp-where" id="bp-where"></span><span class="bp-stale" id="bp-stale" hidden></span><div class="spacer"></div>
        <span class="bp-zoom" id="bp-zoom"><button class="btn sm" data-z="-" title="Zoom out (-)">−</button><span id="bp-pct">100%</span><button class="btn sm" data-z="+" title="Zoom in (+)">+</button><button class="btn sm" data-z="fit" title="Fit the sheet (F)">Fit</button></span>
        <button class="btn sm" id="bp-mark" title="Draw on this sheet and send it to the chat">Mark up</button>
        <a class="btn sm primary" target="_blank" href="/files/${esc(b.pdf)}">Download PDF</a></div>
      <div class="bp-view" id="bp-view"><div class="bp-list" id="bp-list"></div><img id="bp-img" draggable="false" alt=""></div>
      <div class="bp-strip">${strip}</div>`;
    $('#bp-list').innerHTML = partsList(b, sheets);
    bindViewer();
  }
  stale(''); showSheet(bpage.i);
}
// a part as the maker counts it: "Front left leg" made twice (its mirror twin) is "Front leg"; numbers go
const sheetName = (n, qty) => { const t = pretty(String(n).split(' / ')[0]).replace(/\s+\d+$/, '');
  return qty > 1 ? cap1(t.replace(/\b(left|right)\s*/gi, '').trim()) || t : t; };
function partsList(b, sheets) {
  // (leg_fl, dowel_lb0: one row per kind of part - same name after its position, same blank, same material)
  const kind = n => sheetName(n, 2);
  const merge = rows => { const m = new Map(); for (const r of rows) { const sz = blank(r), k = kind(r.name) + '|' + sz + '|' + (r.material || '');
    const o = m.get(k); if (o) o.qty += r.qty; else m.set(k, { qty: r.qty, name: kind(r.name), sz, material: r.material || '', i: r.i }); } return [...m.values()]; };
  const cut = merge(sheets.map((x, i) => ({ ...x, i: i + 1 })).filter(x => x.kind === 'part')).sort((a, c) => parseFloat(c.sz) - parseFloat(a.sz));
  const buy = merge(b.parts.filter(x => x.source === 'bought').map(x => ({ ...x, name: String(x.name).split('_')[0] })));
  return `<div class="bp-doc"><h2>What you need</h2>
    <h3>Cut</h3><p class="help">Each part's blank, the board or bar it is cut from (mm, longest side first). Click a row for its drawing.</p>
    <table class="bsheet"><tr><th>Qty</th><th>Part</th><th>Blank</th><th>Material</th></tr>${cut.map(x => `<tr class="go" data-i="${x.i + 1}"><td>${x.qty}</td><td>${esc(x.name)}</td><td>${x.sz}</td><td>${esc(x.material)}</td></tr>`).join('')}</table>
    ${buy.length ? `<h3>Buy</h3><table class="bsheet"><tr><th>Qty</th><th>Part</th><th colspan="2">Size</th></tr>${buy.map(x => `<tr><td>${x.qty}</td><td>${esc(x.name)}</td><td colspan="2">${x.sz}</td></tr>`).join('')}</table>` : ''}
    <p class="help">Then the assembly sheet shows where each part goes; each part's sheet has its dimensions.</p></div>`;
}
function showSheet(i) {
  const pg = bpage.pages?.[i]; if (!pg) return;
  bpage.i = i;
  $$('#bpage .bp-th').forEach(t => t.classList.toggle('on', +t.dataset.i === i));
  $('#bpage .bp-th.on')?.scrollIntoView({ block: 'nearest', inline: 'nearest' });
  $('#bp-where').textContent = pg.list ? '' : `${pg.cap}${pg.qty > 1 ? ` · make ${pg.qty}` : ''}${pg.kind === 'part' ? ` · ${blank(pg)} mm` : ''}${pg.material ? ' · ' + pg.material : ''}`;
  $('#bp-zoom').style.visibility = $('#bp-mark').style.visibility = pg.list ? 'hidden' : '';
  $('#bp-list').hidden = !pg.list; const img = $('#bp-img'); img.hidden = !!pg.list;
  if (pg.list) return;
  if (img.dataset.src !== pg.src) { img.dataset.src = pg.src; img.onload = () => zoomFit(); img.src = pg.src; } else zoomFit();
}
function zoomSet(s, px, py) {                             // (s: the sheet's scale; px, py: the point that stays put)
  const z = bpage.z, v = $('#bp-view'), img = $('#bp-img');
  if (px == null) { px = v.clientWidth / 2; py = v.clientHeight / 2; }
  s = Math.min(Math.max(s, z.fit * 0.5), z.fit * 16);
  z.x = px - (px - z.x) * s / z.s; z.y = py - (py - z.y) * s / z.s; z.s = s;
  img.style.width = z.w * s + 'px'; img.style.transform = `translate(${z.x}px, ${z.y}px)`;   // (the width, not a scale: an SVG redrawn sharp)
  $('#bp-pct').textContent = Math.round(s / z.fit * 100) + '%';
}
function zoomFit() {
  const v = $('#bp-view'), img = $('#bp-img'), w = img.naturalWidth || 1587, h = img.naturalHeight || 1123;
  const fit = Math.min((v.clientWidth - 40) / w, (v.clientHeight - 40) / h);
  bpage.z = { w, h, fit, s: fit, x: (v.clientWidth - w * fit) / 2, y: (v.clientHeight - h * fit) / 2 };
  zoomSet(fit, 0, 0);
}
function bindViewer() {
  const v = $('#bp-view');
  v.addEventListener('wheel', e => {
    if (!bpage.z || $('#bp-img').hidden) return;
    e.preventDefault(); const r = v.getBoundingClientRect();
    zoomSet(bpage.z.s * Math.exp(-e.deltaY * (e.ctrlKey ? 0.01 : 0.002)), e.clientX - r.left, e.clientY - r.top);
  }, { passive: false });
  let drag = null;
  v.addEventListener('pointerdown', e => { if ($('#bp-img').hidden || e.button) return; drag = { x: e.clientX, y: e.clientY }; v.setPointerCapture(e.pointerId); v.classList.add('drag'); });
  v.addEventListener('pointermove', e => { if (!drag) return; const z = bpage.z; z.x += e.clientX - drag.x; z.y += e.clientY - drag.y; drag = { x: e.clientX, y: e.clientY }; zoomSet(z.s, 0, 0); });
  v.addEventListener('pointerup', () => { drag = null; v.classList.remove('drag'); });
  v.addEventListener('dblclick', e => { if ($('#bp-img').hidden) return; const r = v.getBoundingClientRect(); zoomSet(bpage.z.s * 2.5, e.clientX - r.left, e.clientY - r.top); });
}
window.addEventListener('resize', () => { if (bpage.open && bpage.z && !$('#bp-img').hidden) zoomFit(); });
function openBuild(on = true) {
  bpage.open = on; $('#app').classList.toggle('build', on);
  // (the drawing page beside the chat alone: sliders belong where the shape is seen changing; the tab comes back after)
  if (on) { bpage.tab = $('#tabs .tab.on[data-p]')?.dataset.p; openTab('chat'); } else if (bpage.tab) openTab(bpage.tab);
  $$('#mainview button').forEach(x => x.classList.toggle('on', (x.dataset.v === 'build') === on));
  buildPage(); if (!on) setTimeout(() => window.dispatchEvent(new Event('resize')), 0);   // (the model's canvas back to its size)
}
$$('#mainview button').forEach(x => x.onclick = () => openBuild(x.dataset.v === 'build'));
$('#bpage').addEventListener('click', e => {
  const t = e.target.closest('.bp-th, tr.go'); if (t) return showSheet(+t.dataset.i);
  const z = e.target.closest('[data-z]'); if (z) return z.dataset.z === 'fit' ? zoomFit() : zoomSet(bpage.z.s * (z.dataset.z === '+' ? 1.5 : 1 / 1.5));
  if (e.target.closest('#bp-mark')) { const pg = bpage.pages[bpage.i]; return openImage('/files/' + pg.png); }
});
document.addEventListener('keydown', e => {
  if (!bpage.open || e.target.closest('input, textarea') || e.metaKey || e.ctrlKey || $('#lightbox').classList.contains('on')) return;
  const sheet = bpage.z && !$('#bp-img')?.hidden;
  if (e.key === 'Escape') openBuild(false);
  else if (e.key === 'ArrowRight' || e.key === 'ArrowDown') { e.preventDefault(); showSheet(Math.min(bpage.i + 1, bpage.pages.length - 1)); }
  else if (e.key === 'ArrowLeft' || e.key === 'ArrowUp') { e.preventDefault(); showSheet(Math.max(bpage.i - 1, 0)); }
  else if (sheet && (e.key === 'f' || e.key === '0')) { e.stopPropagation(); zoomFit(); }
  else if (sheet && (e.key === '+' || e.key === '=')) zoomSet(bpage.z.s * 1.5);
  else if (sheet && e.key === '-') zoomSet(bpage.z.s / 1.5);
}, true);
function renderImages() {
  const info = currentInfo(), el = $('#p-imgs');
  let imgs = info?.images || [];
  const cap = { 'render.png': 'Colour render', 'views_color.png': 'Six views, a colour per part', 'views.png': 'Six views', 'exploded.png': 'Exploded', 'closeups.png': 'Close-ups', 'schematic.png': 'Schematic', 'look.png': 'Look', 'drawing.png': 'Engineering drawing' };
  buildPage();
  const lk = info && info.status !== 'error' ? lookBlock(info) : '';
  if (!imgs.length) { el.innerHTML = lk + `<div class="empty"><b>${info && ['done', 'error', 'superseded'].includes(info.status) ? 'No images' : 'Rendering...'}</b>The render and the review views appear here when they are made.</div>`; return; }
  const card = i => `<div class="imgc" data-src="/files/${esc(i)}"><img loading="lazy" src="/files/${esc(i)}"><div class="cap"><span>${esc(cap[i.split('/').pop()] || i.split('/').pop())}</span><span>${vname(info.n)}</span></div></div>`;
  const forCheck = i => /\/(closeups|views_color)\.png$/.test(i);   // (made for the design check: each bought part's seat zoomed, a colour per part)
  const chk = imgs.filter(forCheck);
  el.innerHTML = lk + `<div class="imgs">${imgs.filter(i => !forCheck(i)).map(card).join('')}</div>` +
    (chk.length ? `<details class="chkimgs"><summary class="sec">Check images</summary><div class="help">What the design check looks at: every bought part where it sits, zoomed in, and each part in its own colour.</div><div class="imgs">${chk.map(card).join('')}</div></details>` : '');
}
$('#p-imgs').onclick = e => { const c = e.target.closest('.imgc'); if (c) openImage(c.dataset.src); };
// the review image, full size, with its own markup: feedback on a render or a drawing (a dimension, a view)
const lb = { marks: [], cur: null, tool: 'circle', src: '' };
const lbInk = $('#lb-ink'), lbx = lbInk.getContext('2d');
function openImage(src) {
  lb.src = src; lb.marks = []; $('#lb-text').value = '';
  const img = $('#lb-img'); img.onload = () => fitLbInk(); img.src = src;
  $('#lightbox').classList.add('on'); setTimeout(fitLbInk, 50);
}
// the assembly video: made once per version in the background (about a minute), then played over the model
const asm = { want: null };
function showAssembly(file, n) {
  const url = '/files/' + file, gif = file.endsWith('.gif'), vid = $('#vid');
  vid.hidden = gif; $('#vid-gif').hidden = !gif;
  if (gif) $('#vid-gif').src = url; else { vid.src = url; vid.play().catch(() => {}); }
  $('#vid-dl').href = url; $('#vid-t').textContent = `Assembly · ${vname(n)}`;
  $('#vidbox').classList.add('on');
}
function closeAssembly() { $('#vidbox').classList.remove('on'); $('#vid').pause(); }
$('#vid-close').onclick = closeAssembly;
$('#btn-assembly').onclick = async () => {
  const info = currentInfo(), n = info?.n;
  if (n == null || info.status !== 'done') return toast('The video is made from a finished build: wait for this one to finish', '', 5000);
  if (asm.want === n) return toast('Still making the assembly video...', '', 3000);
  const r = await api('/api/assembly', { v: n });
  if (r?.file) return showAssembly(r.file, n);
  if (!r?.ok) return toast('The assembly video could not start: ' + esc(r?.error || ''), 'bad', 8000);
  asm.want = n; $('#btn-assembly').classList.add('busy');
  toast('Making the assembly video: about a minute', '', 6000);
};
function closeImage() { $('#lightbox').classList.remove('on'); lb.marks = []; }
function fitLbInk() {
  const img = $('#lb-img'), st = $('#lb-stage').getBoundingClientRect(), r = img.getBoundingClientRect();
  lbInk.style.left = (r.left - st.left) + 'px'; lbInk.style.top = (r.top - st.top) + 'px';
  lbInk.style.width = r.width + 'px'; lbInk.style.height = r.height + 'px';
  const pr = window.devicePixelRatio || 1; lbInk.width = Math.round(r.width * pr); lbInk.height = Math.round(r.height * pr);
  drawLb();
}
window.addEventListener('resize', () => { if ($('#lightbox').classList.contains('on')) fitLbInk(); });
function drawLb() {
  const pr = lbInk.width / Math.max(1, lbInk.clientWidth);
  lbx.setTransform(1, 0, 0, 1, 0, 0); lbx.clearRect(0, 0, lbInk.width, lbInk.height);
  for (const m of [...lb.marks, ...(lb.cur ? [lb.cur] : [])]) drawMark(lbx, m, pr);
}
$$('#lb-tools button').forEach(b => b.onclick = () => { lb.tool = b.dataset.t; $$('#lb-tools button').forEach(x => x.classList.toggle('on', x === b)); });
lbInk.addEventListener('pointerdown', e => { const r = lbInk.getBoundingClientRect(); lbInk.setPointerCapture(e.pointerId); lb.cur = { kind: lb.tool, color: inkColor, pts: [[e.clientX - r.left, e.clientY - r.top]] }; });
lbInk.addEventListener('pointermove', e => { if (!lb.cur) return; const r = lbInk.getBoundingClientRect(), p = [e.clientX - r.left, e.clientY - r.top]; if (lb.cur.kind === 'pen') lb.cur.pts.push(p); else lb.cur.pts[1] = p; drawLb(); });
lbInk.addEventListener('pointerup', () => {
  const m = lb.cur; lb.cur = null; if (!m) return;
  const ok = m.kind === 'pen' ? m.pts.length > 2 : m.pts[1] && Math.hypot(m.pts[1][0] - m.pts[0][0], m.pts[1][1] - m.pts[0][1]) > 6;
  if (ok) { lb.marks.push(m); m.n = lb.marks.length; }
  drawLb(); $('#lb-text').focus();
});
$('#lb-undo').onclick = () => { lb.marks.pop(); drawLb(); };
$('#lb-close').onclick = closeImage;
$('#lightbox').addEventListener('click', e => { if (e.target.id === 'lightbox' || e.target.id === 'lb-stage') closeImage(); });
$('#lb-text').addEventListener('keydown', e => { e.stopPropagation(); if (e.key === 'Enter') { e.preventDefault(); sendImageFeedback(); } if (e.key === 'Escape') closeImage(); });
$('#lb-send').onclick = () => sendImageFeedback();
async function sendImageFeedback() {
  const text = $('#lb-text').value.trim();
  if (!text && !lb.marks.length) { toast('Mark the image or write what should change.'); return; }
  const img = $('#lb-img'), W = img.naturalWidth, H = img.naturalHeight, dw = lbInk.clientWidth, dh = lbInk.clientHeight;
  const c = document.createElement('canvas'); c.width = W; c.height = H; const x = c.getContext('2d');
  x.drawImage(img, 0, 0); for (const m of lb.marks) drawMark(x, m, W / dw);
  const clean = document.createElement('canvas'); clean.width = W; clean.height = H; clean.getContext('2d').drawImage(img, 0, 0);
  const rel = decodeURIComponent(lb.src.replace(/^\/files\//, ''));
  const vm = /versions\/v(\d+)\//.exec(rel);
  const body = { text, apply: 'agent', version: vm ? +vm[1] : V.shown, selected: [...P.sel], view: { image: rel },
    marks: lb.marks.map(m => ({ kind: m.kind === 'pen' && Math.hypot(m.pts[0][0] - m.pts.at(-1)[0], m.pts[0][1] - m.pts.at(-1)[1]) < 24 ? 'lasso' : m.kind, color: m.color,
      points2d: m.pts.map(p => [p[0] / dw, p[1] / dh]), parts: [], points3d: [], center3d: null })),
    pins: [], image_marked: c.toDataURL('image/png'), image_clean: clean.toDataURL('image/png') };
  const r = await api('/api/feedback', body);
  if (!r.ok) { toast('Could not save: ' + esc(r.error), 'bad'); return; }
  toast(`<b>${r.id}</b> (on ${esc(rel.split('/').pop())}) saved for the agent.`, 'ok'); closeImage(); refreshState();
}
// history
const SRC = { start: 'first build', saved: 'file saved', params: 'slider change', restore: 'restore', rebuild: 'rebuild', llm: 'AI edit', agent_build: "Claude's edit" };
// a version's code, or the SolidCraft design it was built from, is not what the files hold now (Restore / Undo have
// something to put back; versions of a .sc design all share the program's hash, the design's tells them apart)
function differs(v) { return v.hash !== state.hash || (!!v.design_hash && !!state.design_hash && v.design_hash !== state.design_hash); }
function renderHistory() {
  const el = $('#p-hist'), vs = [...state.versions].reverse();
  $('#b-hist').textContent = vs.length;
  if (!vs.length) { el.innerHTML = '<div class="empty"><b>No versions yet</b></div>'; return; }
  const busyN = state.busy?.n;
  el.innerHTML = `<div class="help" style="margin-bottom:8px">Every build is kept. Click one to look at it; <b>Restore</b> writes its code back to the program and rebuilds it as a new version.</div>` + vs.map(v => {
    const st = v.n === busyN ? 'run' : v.status;
    const pv = state.versions.find(x => x.n === prevVersionOf(v.n));
    const dlt = v.n_feedback != null && pv?.n_feedback != null && pv.n_feedback !== v.n_feedback ? (v.n_feedback < pv.n_feedback ? ` ▼${pv.n_feedback - v.n_feedback}` : ` ▲${v.n_feedback - pv.n_feedback}`) : '';
    const stTxt = v.n === busyN ? (v.status || 'building') : v.status === 'done' ? (v.n_feedback ? `${v.n_feedback} finding${v.n_feedback > 1 ? 's' : ''}${dlt}` : (v.n_feedback === 0 ? `clean${dlt}` : 'done')) : v.status;
    const cls = st === 'done' && v.n_feedback ? 'warn' : st;
    return `<div class="vrow ${v.n === state.current ? 'cur' : ''} ${v.n === V.shown ? 'view' : ''} ${isEdit(v.n) ? 'edit' : ''}" data-n="${v.n}">
      <div class="vn">${vshort(v.n)}</div><div class="vb"><div class="vl">${esc(v.source === 'params' ? editLabel(v.label) : v.label || SRC[v.source] || v.source)}</div>
      ${v.parent != null && v.parent !== prevVersionOf(v.n) && v.parent !== v.n ? `<div class="vm" style="color:var(--info)">↳ from ${vname(v.parent)}</div>` : ''}
      <div class="vm">${esc(SRC[v.source] || v.source)} · ${ago(v.created)}${v.seconds?.geometry ? ` · geom ${fmt(v.seconds.geometry)} s` : ''}${v.seconds?.total ? ` · ${fmt(v.seconds.total)} s` : ''}</div></div>
      <div style="display:flex;flex-direction:column;gap:4px;align-items:flex-end"><span class="st ${cls}">${esc(stTxt)}</span>
      <span style="display:flex;gap:4px">${v.n > 1 ? `<button class="btn sm diff" title="What changed in the code against the version before">Diff</button>` : ''}${v.status !== 'superseded' && v.status !== 'queued' && differs(v) ? `<button class="btn sm restore" title="Write this version's code${v.design_hash ? ' and SolidCraft design' : ''} back">Restore</button>` : ''}</span></div></div>
      <div class="vdiff" data-n="${v.n}" style="display:none"></div>`;
  }).join('');
}
$('#p-hist').onclick = async e => {
  const row = e.target.closest('.vrow'); if (!row) return;
  const n = +row.dataset.n;
  if (e.target.closest('.diff')) {
    const box = $(`.vdiff[data-n="${n}"]`, $('#p-hist'));
    if (box.style.display !== 'none') { box.style.display = 'none'; return; }
    const d = await api(`/api/diff?v=${n}`);
    if (d.diff == null) { toast('Diff: ' + esc(d.error || 'not available'), 'bad'); return; }
    box.innerHTML = `<div class="vm" style="margin:2px 2px 4px">${vname(d.a)} → ${vname(d.b)} · +${d.added} −${d.removed} lines</div><pre class="code diffc">${
      esc(d.diff || '(the same code)').split('\n').map(l => l.startsWith('+') && !l.startsWith('+++') ? `<span class="da">${l}</span>` : l.startsWith('-') && !l.startsWith('---') ? `<span class="dr">${l}</span>` : l.startsWith('@@') ? `<span class="dh">${l}</span>` : l).join('\n')}</pre>` +
      (d.design_diff ? `<div class="vm" style="margin:6px 2px 4px">In the SolidCraft design</div><pre class="code diffc">${esc(d.design_diff)}</pre>` : '');
    box.style.display = ''; return;
  }
  if (e.target.closest('.restore')) {
    const v = state.versions.find(x => x.n === n);
    if (!confirm(`Write ${vname(n)}'s code back to ${state.program_name}${v?.design_hash ? ' (and its SolidCraft design as it was)' : ''} and rebuild it?`)) return;
    const r = await api('/api/restore', { v: n }); if (r.ok) toast(`Restoring ${vname(n)} as ${vname(r.v)}${r.designs?.length ? ` (${esc(r.designs.join(', '))} put back)` : ''}`, 'ok'); else toast(esc(r.error), 'bad');
    follow = true; return;
  }
  await viewVersion(n, n !== state.current);
};
// activity: feedback bundles and what the agent says
const sayLog = [];
let sayHlT = 0;
function renderActivity() {
  const el = $('#p-act');
  const items = [];
  for (const f of state.feedback || []) items.push({ t: f.created, html: actFeedback(f) });
  for (const s of sayLog) items.push({ t: s.t, html: `<div class="act-item"><div class="av ${s.by === 'llm' ? 'agent' : s.by === 'agent' ? 'agent' : 'sys'}">${s.by === 'llm' ? 'AI' : s.by === 'agent' ? 'A' : 'i'}</div><div class="ab"><div class="at">${esc(s.text)}</div><div class="am">${s.by === 'llm' ? 'model' : s.by || 'viewer'} · ${ago(s.t)}${(s.parts || []).map(p => ` <span class="pill">${esc(p)}</span>`).join('')}</div></div></div>` });
  items.sort((a, b) => b.t - a.t);
  const pend = (state.feedback || []).filter(f => f.status === 'pending' || f.status === 'taken').length;
  $('#b-act').textContent = pend || (state.feedback || []).length;
  $('#b-act').className = 'badge' + (pend ? ' bad' : '');
  const keepDiffs = $$('.aidiff', el);
  el.innerHTML = `<div class="help" style="margin-bottom:6px">The agent reads each one with <kbd>python -m cad_bench.studio_view next ${esc(state.out || 'out/')}</kbd>; its replies (<kbd>say</kbd>, <kbd>done</kbd>) show here.</div>` +
    (items.length ? items.map(i => i.html).join('') : '<div class="empty"><b>No feedback yet</b>Pick a tool in the toolbar, circle what should change, and write it.</div>');
  for (const d of keepDiffs.reverse()) el.prepend(d);
}
function actFeedback(f) {
  const st = { pending: ['waiting for the agent', 'warn'], taken: ['the agent is on it', 'run'], applied: [f.applied_in ? `applied in ${vname(f.applied_in)}` : 'applied', 'done'], error: ['failed', 'error'], cancelled: ['withdrawn', 'superseded'] }[f.status] || [f.status, ''];
  return `<div class="act-item"><div class="av you">You</div><div class="ab"><div class="at">${esc(f.text || '(marks only)')}</div>
    <div class="am"><span>${esc(f.id)}</span><span class="st ${st[1]}">${esc(st[0])}</span>${f.version ? `<span>on ${vname(f.version)}</span>` : ''}${(f.parts || []).slice(0, 4).map(p => `<span class="pill">${esc(p)}</span>`).join('')}
    ${f.status === 'pending' ? `<a href="#" data-cancel="${esc(f.id)}" style="color:var(--fg3)">withdraw</a>` : ''}</div>
    ${f.note ? `<div class="at" style="color:var(--fg2);margin-top:4px">↳ ${esc(f.note)}</div>` : ''}${f.error ? `<div class="at" style="color:var(--bad)">${esc(f.error)}</div>` : ''}
    <div style="margin-top:6px"><img src="/files/feedback/${esc(f.id)}/marked.png" class="fbthumb" data-zoom loading="lazy" onerror="this.remove()"></div></div></div>`;
}
$('#p-act').onclick = async e => {
  const c = e.target.closest('[data-cancel]'); if (c) { e.preventDefault(); await api('/api/feedback/cancel', { id: c.dataset.cancel }); refreshState(); return; }
  const z = e.target.closest('[data-zoom]'); if (z) openImage(z.getAttribute('src'));
};

// the model's edit, shown as a diff before it is built: a countdown, Hold, Apply now, Discard
let aiTimer = 0;
function showAiDiff(ev) {
  openTab('act');
  const box = document.createElement('div'); box.className = 'aidiff'; box.dataset.id = ev.id;
  const lines = esc(ev.diff || '').split('\n').map(l => l.startsWith('+') && !l.startsWith('+++') ? `<span class="da">${l}</span>` : l.startsWith('-') && !l.startsWith('---') ? `<span class="dr">${l}</span>` : l.startsWith('@@') ? `<span class="dh">${l}</span>` : l).join('\n');
  box.innerHTML = `<div class="aih"><b>The model's edit</b> <span class="vm">+${ev.added} −${ev.removed} lines</span><span class="spacer"></span><span class="cd" id="ai-cd"></span></div>
    ${ev.note ? `<div class="at">${esc(ev.note)}</div>` : ''}<pre class="code diffc">${lines}</pre>
    <div class="ib"><button class="btn sm" data-g="hold">Hold</button><button class="btn sm primary" data-g="apply">Apply now</button><button class="btn sm ghost" data-g="discard">Discard</button></div>`;
  $('#p-act').prepend(box);
  let left = ev.seconds || 2.5;
  clearInterval(aiTimer);
  const tick = () => { const c = box.querySelector('.cd'); if (c && !box.dataset.held) c.textContent = left > 0 ? `building in ${left.toFixed(1)} s` : 'building...'; left -= 0.1; if (left < -0.1) clearInterval(aiTimer); };
  tick(); aiTimer = setInterval(tick, 100);
  box.onclick = async e => { const g = e.target.closest('[data-g]')?.dataset.g; if (!g) return;
    if (g === 'hold') { box.dataset.held = 1; box.querySelector('.cd').textContent = 'held: apply or discard'; }
    await api('/api/feedback/gate', { id: ev.id, decision: g }); };
}
function aiGateShown(ev) {
  const box = $(`.aidiff[data-id="${ev.id}"]`); if (!box) return;
  if (ev.decision !== 'hold') { clearInterval(aiTimer); box.querySelector('.cd').textContent = ev.decision === 'apply' ? 'building...' : 'discarded'; box.querySelector('.ib').remove(); }
}

// ------------------------------------------------------------------------------------------------ the stage pill
const stage = { n: null, t0: null, steps: [0, 0, 0], text: '', cls: '', timer: 0 };
function setStage(cls, text, n, steps) {
  stage.cls = cls; stage.text = text; if (n !== undefined) stage.n = n; if (steps) stage.steps = steps;
  const el = $('#stage'); el.className = 'stage ' + cls; $('#stage-txt').textContent = text;
  $$('#steps i').forEach((b, i) => { b.className = ['', 'on', 'done', 'err'][stage.steps[i]] || ''; });
  $('#steps').title = 'geometry · checks · renders';
  clearInterval(stage.timer);
  const tick = () => { $('#stage-tm').textContent = stage.t0 && cls === 'run' ? fmt((Date.now() / 1000 - stage.t0), 1) + ' s' : ''; };
  tick(); if (cls === 'run') stage.timer = setInterval(tick, 100);
  $('#stage-stop').hidden = cls !== 'run';
}
$('#stage-stop').onclick = async () => { await api('/api/stop', {}); setStage('', 'Stopped: say what to change'); openTab('chat'); $('#chat-text').focus(); };

// ------------------------------------------------------------------------------------------------ state and the live stream
let state = { versions: [], params: [], feedback: [] };
let follow = true;                                      // (show each new version as it comes; off while looking at an old one)
async function refreshState() {
  state = await api('/api/state');
  $('#prog').textContent = state.title || '-'; $('#prog').title = 'Switch design';
  const slug = (state.title || '').toLowerCase().replace(/[^a-z0-9]+/g, '-').replace(/^-|-$/g, '');   // (the address
  if (slug && location.pathname !== '/' + slug) history.replaceState(null, '', '/' + slug + location.search + location.hash);   //  names the design)
  document.title = `${state.title || 'Design'} · Prometheus`;
  $$('#tier button').forEach(b => b.classList.toggle('on', b.dataset.t === state.tier));
  renderParams(); renderHistory(); renderActivity(); updateComposer(); updateVChip();
  if (state.chat) { chat.msgs = state.chat.messages; chat.busy = state.chat.busy; chat.terminal = state.chat.terminal; renderChat(); }
  return state;
}
function updateVChip() {
  const vn = V.shown ?? state.current;
  $('#vchip').textContent = vname(vn); $('#vchip').style.display = vn == null ? 'none' : '';
  const viewOld = V.shown != null && state.current != null && V.shown !== state.current;
  $('#viewing').style.display = viewOld ? '' : 'none';
  $('#viewing').textContent = viewOld ? `viewing an older version · back to ${vname(state.current)}` : '';
}
$('#viewing').onclick = () => { follow = true; viewVersion(state.current, false); };
async function viewVersion(n, pinned) {
  if (n == null) return;
  follow = !pinned;
  const info = await versionInfo(n, true);
  if (!info || info.error) return;
  if (info.geom?.parts?.length) {
    const set = await loadSet(n, info);
    if (cmp.on) $('#btn-compare').click();
    if (V.shown !== n && P.hl) highlight(null, false);  // (a finding's highlight belongs to its version)
    showSet(set);
    const pv = prevVersionOf(n);
    if (pv != null && !V.sets.has(pv)) versionInfo(pv).then(i => i && !i.error && i.geom ? loadSet(pv, i).then(updateChanged) : 0);
    V.prevOfCurrent = pv;
  }
  renderFindings(); renderImages(); renderHistory(); updateVChip(); hudDefault(); updateMotionButton(); renderInspector(); renderParams();
  const pvn = prevVersionOf(n);
  if (pvn != null && !infoCache.has(pvn)) versionInfo(pvn).then(() => { if (V.shown === n) renderFindings(); });
  if (motion.on && motion.v !== n) stopMotion();
  if (info.status === 'error' && info.error) showBanner(failText(n, info.error), info.traceback || '');
  else hideBanner();
}
function failText(n, err) {
  const cpu = /CPU limit/.test(err || '') ? ' A big design may need more: start the viewer with STUDIO_BUILD_TIMEOUT=900 (CPU seconds).' : '';
  const shown = state.current != null && state.current !== n ? ` (showing ${vname(state.current)}, the last that built)` : state.current == null ? ' Nothing has built yet: fix the program and save, or press Rebuild.' : '';
  return `${vname(n)} did not build: ${err || ''}${cpu}${shown}`;
}
function noBuildYet() {                                  // (the first build failed: no spinner, say where the error is)
  const latest = state.versions?.at(-1);
  if (state.current != null || state.busy) return;
  $('#loading').classList.toggle('failed', latest?.status === 'error');
  $('#loading-txt').textContent = latest?.status === 'error' ? `${vname(latest.n)} did not build: the error is above and under Findings.` : 'No version yet: save the program or press Rebuild.';
}
function showBanner(t, pre, cls = '') { $('#banner').className = 'banner on ' + cls; $('#banner-t').textContent = t; $('#banner-pre').textContent = pre || ''; $('#banner-pre').style.display = pre ? '' : 'none'; }
function hideBanner() { $('#banner').className = 'banner'; }
$('#banner-x').onclick = hideBanner;

async function onEvent(ev) {
  const k = ev.kind;
  if (k === 'build') {
    stage.t0 = ev.t; setStage('run', `Building the model (${SRC[ev.source] || 'update'})...`, ev.v, [0, 0, 0]);
    await refreshState();
  } else if (k === 'stage' && ev.stage === 'stopped') {
    vp.classList.remove('building'); setStage('', 'Stopped: say what to change');
  } else if (k === 'stage') {
    if (ev.v !== stage.n) { stage.t0 = ev.t; }
    const steps = ev.stage === 'geometry' || ev.stage === 'agent' ? [1, 0, 0] : [2, 1, 1];
    if ((ev.stage === 'geometry' || ev.stage === 'agent') && follow) vp.classList.add('building');
    setStage('run', ev.message || ev.stage, ev.v, steps);
  } else if (k === 'geometry') {
    setTimeout(() => paramLanded(ev.v), 0); vp.classList.remove('building');
    infoCache.delete(ev.v);
    await refreshState();
    if (follow) {
      const t0 = performance.now(); await viewVersion(ev.v, false); setTimeout(pulseChanged, 150);
      const set = V.sets.get(ev.v), ld = (performance.now() - t0) / 1000;
      toast(`${vname(ev.v)}: geometry in <b>${fmt(ev.seconds)} s</b>${ev.program_s ? ` (program ${fmt(ev.program_s)} s)` : ''}, shown in ${fmt(ld)} s` +
        (set?.reused ? ` · ${set.reused} of ${set.parts.size} parts unchanged` : ''), 'ok', 3200);
    }
    setStage('run', `Model ready · ${state.checks === false ? 'rendering' : 'checking the design'}...`, ev.v, [2, state.checks === false ? 0 : 1, stage.steps[2] || 1]);
  } else if (k === 'checks') {
    infoCache.delete(ev.v); const s = stage.steps.slice(); s[1] = ev.ok === false && ev.error ? 3 : 2;
    if (ev.v === V.shown) { await versionInfo(ev.v, true); renderFindings(); }
    if (ev.error) toast(esc(ev.error), 'bad', 12000);
    setStage(s[2] === 2 ? (ev.n_feedback ? 'warn' : 'ok') : 'run', ev.error ? 'The checks could not finish (see Findings)' : `${ev.n_feedback ? ev.n_feedback + ' issue' + (ev.n_feedback > 1 ? 's' : '') + ' to fix' : 'All checks passed'}${s[2] !== 2 ? ' · rendering...' : ''}`, ev.v, s);
    refreshState();
  } else if (k === 'assembly') {
    if (ev.v === asm.want) {
      asm.want = null; $('#btn-assembly').classList.remove('busy');
      if (ev.ok) showAssembly(ev.file, ev.v); else toast('The assembly video could not be made: ' + esc(ev.error || ''), 'bad', 12000);
    }
  } else if (k === 'drawings') {
    infoCache.delete(ev.v);
    if (ev.v === V.shown) { await versionInfo(ev.v, true); renderImages(); }
    if (!ev.ok) { (bpage.failed ||= new Set()).add(ev.v); buildPage(); toast('The build sheet could not be drawn: ' + esc(ev.error || ''), 'bad', 12000); }
  } else if (k === 'renders' && ev.first_look) {          // (the round's first picture: the checks still run)
    infoCache.delete(ev.v);
    if (ev.v === V.shown) { await versionInfo(ev.v, true); renderImages(); }
    if (ev.v === stage.n) toast(`${vname(ev.v)}: first look in <b>${fmt(ev.seconds)} s</b> · checking the design...`, 'ok', 3200);
  } else if (k === 'renders') {
    infoCache.delete(ev.v); const s = stage.steps.slice(); s[2] = 2;
    if (ev.v === V.shown) { await versionInfo(ev.v, true); renderImages(); }
    if (s[1] === 2) setStage(stage.cls === 'run' ? 'ok' : stage.cls, stage.text.replace(' · rendering...', ''), ev.v, s); else setStage('run', stage.text, ev.v, s);
  } else if (k === 'build_done') {
    if (ev.status !== 'done') paramLanded(ev.v);
    if (ev.status === 'error' && pv.target.size) { pv.target.clear(); applyTransforms(); }   // (it did not build: no preview of it)
    if (ev.status !== 'superseded') vp.classList.remove('building');
    infoCache.delete(ev.v);
    await refreshState();
    if (ev.status === 'error') {
      setStage('bad', 'This version did not build (see Findings)', ev.v, [3, 0, 0]);
      state.failed = { n: ev.v, status: 'error', error: ev.error, traceback: ev.traceback };
      showBanner(failText(ev.v, ev.error), ev.traceback || ''); noBuildYet(); renderFindings();
      if (follow && V.shown !== ev.v) { renderHistory(); }
    } else if (ev.status === 'superseded') {
      if (stage.n === ev.v) setStage('', 'Replaced by a newer change', ev.v, [0, 0, 0]);
    } else {
      const nf = ev.n_feedback;
      setStage(nf ? 'warn' : 'ok', `${nf ? nf + ' issue' + (nf > 1 ? 's' : '') + ' to fix' : nf === 0 ? 'All checks passed' : 'Done'} · ${fmt(ev.seconds?.total)} s`, ev.v, [2, stage.steps[1] === 3 ? 3 : 2, 2]);
      if (ev.v === V.shown) { await versionInfo(ev.v, true); renderFindings(); renderImages(); }
    }
  } else if (k === 'feedback' || k === 'feedback_taken' || k === 'feedback_done') {
    await refreshState();
    if (k === 'feedback_taken') toast(`The ${ev.by === 'llm' ? 'model' : 'agent'} took <b>${esc(ev.id)}</b>.`);
    if (k === 'feedback_done') toast(`<b>${esc(ev.id)}</b>: ${esc(ev.note || (ev.ok ? 'done' : 'not applied'))}`, ev.ok ? 'ok' : 'bad', 6000);
  } else if (k === 'check_graph') {                     // (session 7's check graph: how many checks will run)
    const pv = provisional.get(ev.v) || { steps: 0 }; pv.total = ev.n; pv.cachedN = ev.cached; provisional.set(ev.v, pv);
  } else if (k === 'check_prelim') {
    const pv = provisional.get(ev.v) || { steps: 0 }; (pv.prelim = pv.prelim || []).push(ev); provisional.set(ev.v, pv);
    if (ev.v === V.shown) renderFindings();
  } else if (k === 'check_previous') {                  // (session 7: the last round's answer while this one re-checks)
    const pv = provisional.get(ev.v) || { steps: 0 }; (pv.prev = pv.prev || new Map()).set(ev.step, ev); provisional.set(ev.v, pv);
    if (ev.v === V.shown) renderFindings();
  } else if (k === 'check_step') {
    const pv = provisional.get(ev.v) || { steps: 0 };
    pv.prev?.delete(ev.step);
    pv.steps++; pv.step = ev.step; if (ev.feedback) pv.feedback = ev.feedback; if (ev.advisory) pv.advisory = ev.advisory;
    provisional.set(ev.v, pv);
    if (ev.v === V.shown) renderFindings();
    const of = pv.total ? ` (${Math.min(pv.steps, pv.total)} of ${pv.total})` : '';
    if (ev.v === stage.n) setStage('run', `Checking the design${of}${pv.feedback?.length ? ` · ${pv.feedback.length} to fix so far` : ''}`, ev.v, stage.steps);
  } else if (k === 'look_started') {
    lookBusy.set(ev.v, Date.now()); if (ev.v === V.shown) renderImages();
  } else if (k === 'look' || k === 'look_failed') {
    lookBusy.delete(ev.v);
    const i = infoCache.get(ev.v); if (i && k === 'look') i.looks = [...(i.looks || []), ev.img];
    if (ev.v === V.shown) renderImages();
    if (k === 'look') toast(`Studio render of ${vname(ev.v)} ready (${fmt(ev.seconds?.total, 1)} s)`); else toast('Studio render failed: ' + esc(ev.error || ''), 'bad');
  } else if (k === 'param_parts') {
    const i = infoCache.get(ev.v); if (i) i.param_parts = { moves: ev.moves, skipped: ev.skipped, seconds: ev.seconds, base: ev.base, boxes: ev.boxes, d: ev.d };
    if (ev.v === V.shown) { renderParams(); renderInspector(); renderFindings(); }
  } else if (k === 'ai_diff') { showAiDiff(ev);
  } else if (k === 'ai_gate') { aiGateShown(ev);
  } else if (k === 'motion_frame') { await onMotionFrame(ev);
  } else if (k === 'motion_done') { if (motion.on && ev.v === motion.v && ev.ok === false) $('#mo-status').textContent = 'sweep failed: ' + (ev.error || '');
  } else if (k === 'part') { onPartStreamed(ev);
  } else if (k === 'chat') {
    chat.msgs[ev.i] = ev;
    if (ev.role === 'assistant') chat.live = '';
    if (ev.role === 'assistant' && !$('#p-chat').classList.contains('on')) {
      chat.unseen++; toast(`<b>Claude:</b> ${esc(ev.text.slice(0, 160))}`, '', 7000);
    }
    renderChat();
  } else if (k === 'chat_busy') { chat.busy = ev.busy; if (!ev.busy) { chat.live = ''; chat.status = ''; } renderChat();
  } else if (k === 'chat_delta') { chat.live += ev.text; renderChat();
  } else if (k === 'chat_status') { chat.status = ev.text; if (ev.text !== 'Writing') chat.live = ''; renderChat();
  } else if (k === 'feedback_taken' && chat.busy && chat.msgs.some(m => m && m.fid === ev.id)) { chat.status = 'Your terminal session is on it'; renderChat();
  } else if (k === 'chat_clear') { chat.msgs = []; renderChat();
  } else if (k === 'say') {
    sayLog.push(ev); renderActivity();
    toast(`<b>${ev.by === 'llm' ? 'Model' : ev.by === 'agent' ? 'Agent' : 'Viewer'}:</b> ${esc(ev.text)}`, '', 7000);
    if (ev.parts?.length && !P.hl) {                     // (the parts it names glow a few seconds; the camera stays)
      highlight(ev.parts.filter(p => V.parts.has(p)), false);
      clearTimeout(sayHlT); sayHlT = setTimeout(() => { highlight(null, false); renderFindings(); }, 4500);
    }
    if (ev.at) {                                         // (the agent points at a spot: a marker there for a while)
      const w = new THREE.Vector3(...ev.at), box = V.sets.get(V.shown)?.bbox, r = box ? box.getSize(new THREE.Vector3()).length() * 0.18 : 50;
      agentMarks.push({ world: w, text: ev.text.slice(0, 48), until: Date.now() + 15000 });
      flyTo(w.clone().add(camera.position.clone().sub(controls.target).normalize().multiplyScalar(r * 1.6 / Math.sin(camera.fov * Math.PI / 360))), w);
      setTimeout(placeTags, 15100);
    }
  }
}
function connect(since) {
  const es = new EventSource(`/api/stream?since=${since}`);
  let q = Promise.resolve();
  es.onmessage = m => { let ev; try { ev = JSON.parse(m.data); } catch { return; } q = q.then(() => onEvent(ev)).catch(e => console.error(e)); };
  es.onerror = () => { if (es.readyState === 2) { setStage('bad', 'Disconnected from the viewer: retrying...'); setTimeout(() => location.reload(), 3000); } };
}

// ------------------------------------------------------------------------------------------------ top bar actions, keys
$('#btn-undo-ver').onclick = async () => {
  // the newest earlier version whose code, or SolidCraft design, differs from the files as they are now
  const cur = state.versions.find(v => !differs(v) && v.status === 'done') || state.versions.at(-1);
  const prev = [...state.versions].reverse().find(v => v.n < (cur?.n ?? 1e9) && differs(v) && ['done', 'interrupted'].includes(v.status));
  if (!prev) { toast('Nothing to undo: no earlier version with other code or design.'); return; }
  const r = await api('/api/restore', { v: prev.n });
  if (r.ok) { follow = true; toast(`Undo: ${vname(prev.n)}'s ${r.designs?.length ? `design (${esc(r.designs.join(', '))}) and code are` : 'code is'} back, building as ${vname(r.v)}.`, 'ok'); } else toast(esc(r.error), 'bad');
};
$('#btn-build').onclick = async () => { follow = true; const r = await api('/api/build', {}); if (!r.ok) toast(esc(r.error), 'bad'); };
$$('#tier button').forEach(b => b.onclick = async () => { const r = await api('/api/tier', { tier: b.dataset.t }); if (r.ok) { state.tier = r.tier; $$('#tier button').forEach(x => x.classList.toggle('on', x.dataset.t === r.tier)); toast(`Next builds: ${r.tier} tier. <a href="#" id="rb-now">Rebuild now</a>`); $('#rb-now') && ($('#rb-now').onclick = e => { e.preventDefault(); $('#btn-build').click(); }); } });
window.addEventListener('keydown', e => {
  if (e.target.closest('input, textarea')) return;
  const k = e.key.toLowerCase();
  if ($('#helpbox').classList.contains('on')) { if (k === 'escape' || k === '?') $('#helpbox').classList.remove('on'); return; }
  if (k === '?') { $('#helpbox').classList.add('on'); return; }
  if ($('#vidbox').classList.contains('on')) { if (k === 'escape') closeAssembly(); return; }
  if ($('#lightbox').classList.contains('on')) { if (k === 'escape') closeImage(); else if ((e.ctrlKey || e.metaKey) && k === 'z') { lb.marks.pop(); drawLb(); } return; }
  if ((e.ctrlKey || e.metaKey) && k === 'z') { e.preventDefault(); $('#btn-undo-mark').click(); return; }
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (k === 'v' || k === 'escape') { setMode('orbit'); if (k === 'escape') { highlight(null); $$('.find.on').forEach(f => f.classList.remove('on')); } }
  else if (k === 'c') setMode('draw', 'circle'); else if (k === 'd') setMode('draw', 'pen'); else if (k === 'a') setMode('draw', 'arrow');
  else if (k === 'b') setMode('draw', 'box'); else if (k === 'p') setMode('pin'); else if (k === 'm') setMode('measure');
  else if (k === 's') $('#btn-section').click(); else if (k === 'e') $('#btn-explode').click(); else if (k === 'f') fitView(true, null, P.sel.size ? [...P.sel] : null);
  else if (k === 'r') $('#btn-build').click(); else if (k === 'u') $('#btn-undo-ver').click(); else if (k === 'j') $('#btn-motion').click(); else if (k === 'k') $('#btn-joints').click(); else if (k === 'g') $('#btn-assembly').click();
  else if (k === ' ' && motion.on) { e.preventDefault(); $('#mo-play').click(); } else if (k === 'h' && P.sel.size) { for (const n of P.sel) P.hidden.add(n); P.sel.clear(); applyPartStates(); }
  else if (k === 'i' && P.sel.size) { P.isolate = new Set(P.sel); applyPartStates(); fitView(true, null, [...P.sel]); }
  else if (k === '\\' && !e.repeat && V.shown != null && prevVersionOf(V.shown) != null) { if (!cmp.on) $('#btn-compare').click(); setCompare('before'); }
  else if (k === '1') fitView(true, DIRS.iso); else if (k === '2') fitView(true, DIRS.front); else if (k === '3') fitView(true, DIRS.right); else if (k === '4') fitView(true, DIRS.top);
});
window.addEventListener('keyup', e => { if (e.key === '\\' && cmp.on) setCompare('after'); });

// ------------------------------------------------------------------------------------------------ start
setTheme(localStorage.getItem('studio-theme-v2') || 'light');   // (light: the Prometheus look the PCB harness has)
resize(); loop();
(async () => {
  await refreshState();
  let ev = await api('/api/events?since=0'), evAll = [...(ev.events || [])];
  while (ev.events?.length && ev.next < (ev.size || 0)) { ev = await api(`/api/events?since=${ev.next}`); evAll.push(...(ev.events || [])); }
  ev = { events: evAll, next: ev.next };
  for (const e of ev.events || []) if (e.kind === 'say') sayLog.push(e);
  renderActivity();
  const lastBuild = [...(ev.events || [])].reverse().find(e => e.kind === 'build');
  if (state.current != null) await viewVersion(state.current, false);
  else { renderFindings(); renderImages(); }
  if (state.busy) {
    stage.t0 = lastBuild?.t;
    const bv = state.versions.find(x => x.n === state.busy.n), sg = bv?.stages || {};
    const geomDone = !!sg.geometry?.end;
    setStage('run', `${geomDone ? 'Model ready · ' + (state.checks === false ? 'rendering...' : 'checking the design...') : 'Building the model...'}`, state.busy.n,
      geomDone ? [2, sg.checks?.end ? 2 : 1, sg.renders?.end ? 2 : 1] : [1, 0, 0]);
  }
  else if (state.current != null) {
    const v = state.versions.find(x => x.n === state.current);
    setStage(v?.n_feedback ? 'warn' : v?.status === 'error' ? 'bad' : 'ok', v ? (v.n_feedback ? `${v.n_feedback} issue${v.n_feedback > 1 ? 's' : ''} to fix` : v.n_feedback === 0 ? 'All checks passed' : v.status === 'error' ? 'Did not build' : 'Ready') : 'Ready', state.current, [2, 2, 2]);
  } else setStage('', 'Not built yet');
  const latest = state.versions.at(-1);                 // (the newest build failed: say so, over the last good one)
  if (!state.busy && latest && latest.status === 'error' && latest.n !== state.current) {
    const li = await versionInfo(latest.n, true);
    state.failed = li;
    setStage('bad', `The latest change did not build${state.current != null ? ' · showing ' + vname(state.current).toLowerCase() : ''}`, latest.n, [3, 0, 0]);
    showBanner(failText(latest.n, li.error), li.traceback || '');
  }
  noBuildYet(); renderFindings();
  connect(Math.max(ev.next || 0, state.events_pos || 0));
  window.__studio = { V, P, camera, state: () => state, marks, pins, setMode, pick, meas, mode: () => mode, analyseMark, fitView, camState, setCam, submitFeedback, snapshot };
})();
