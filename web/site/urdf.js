// "Your robot": any arm from its URDF (and the meshes it names), dropped
// on the page and planned by the same WebAssembly planner as the Panda.
import * as THREE from 'three';
import { RoomEnvironment } from './vendor/three/RoomEnvironment.js';
import { OrbitControls } from './vendor/three/OrbitControls.js';
import { aoRenderer, robotCell } from './cell.js';

// ------------------------------------------------------------------ wasm

async function loadWasm() {
  const res = await fetch('robot_manipulation_web.wasm');
  const { instance } = WebAssembly.instantiateStreaming
    ? await WebAssembly.instantiateStreaming(res, {}).catch(async () =>
        WebAssembly.instantiate(await (await fetch('robot_manipulation_web.wasm')).arrayBuffer(), {}))
    : await WebAssembly.instantiate(await res.arrayBuffer(), {});
  return instance.exports;
}
const wasm = await loadWasm();
const enc = new TextEncoder();
const dec = new TextDecoder();

/** One request to the planner; throws its error. */
function call(req) {
  const bytes = enc.encode(JSON.stringify(req));
  const ptr = wasm.alloc(bytes.length);
  new Uint8Array(wasm.memory.buffer, ptr, bytes.length).set(bytes);
  const n = wasm.call(ptr, bytes.length);
  const reply = JSON.parse(dec.decode(new Uint8Array(wasm.memory.buffer, wasm.out_ptr(), n)));
  if (reply.error) throw new Error(reply.error);
  return reply;
}

// ------------------------------------------------------------------ scene

const view = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.87;
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
view.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xc9d0d6);
scene.fog = new THREE.Fog(scene.background, 9, 24);
const room = new RoomEnvironment();
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(room, 0.04).texture;
scene.environmentRotation.x = Math.PI / 2;
scene.environmentIntensity = 0.65;
room.dispose();
pmrem.dispose();

const camera = new THREE.PerspectiveCamera(42, 1, 0.005, 60);
camera.up.set(0, 0, 1);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x8a96a3, 0.6));
const sun = new THREE.DirectionalLight(0xfffaf3, 2.4);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
scene.add(sun, sun.target);

// The robot stands in the same cell as the Panda's page, sized to its reach:
// the mat and fence well beyond what it can reach (the camera stays inside),
// the walls and racks beyond the fence. Rebuilt for each robot.
let cell = null;
function buildCell(reach) {
  const h = Number(Math.max(1.0, 2.4 * reach).toFixed(2));
  // a Panda's cable is 12 mm in radius; a small arm's is thinner
  const cable = Number(Math.min(0.012, Math.max(0.004, 0.012 * reach)).toFixed(3));
  const key = `${h} ${cable}`;
  if (cell && cell.userData.key === key) return;
  if (cell) {
    scene.remove(cell);
    cell.traverse((o) => { if (o.isMesh) { o.geometry.dispose(); o.material.map?.dispose(); o.material.dispose(); } });
  }
  const w = 2 * h + 3.4, d = 2 * h + 4.0;
  cell = robotCell(scene, { floorZ: 0, cell: { x0: -h, x1: h, y0: -h, y1: h }, room: { w, d },
    racks: [[-w / 2 + 0.4, 0.3, Math.PI / 2], [-0.2, d / 2 - 0.4, 0], [-0.4, -d / 2 + 0.4, Math.PI]],
    props: {
      cabinet: [-w / 2 + 0.25, -1.25, 0], bench: [w / 2 - 0.85, d / 2 - 0.4, -Math.PI / 2],
      pallet: [w / 2 - 0.5, d / 2 - 1.6, Math.PI], door: [w / 2 - 0.03, -d / 2 + 1.0, Math.PI],
      extinguisher: [-w / 2 + 0.01, -d / 2 + 0.5, 0],
    },
    bases: [[0, 0]], cable });
  cell.userData.key = key;
}

const linkMat = new THREE.MeshPhysicalMaterial({ color: 0xeef1f4, roughness: 0.35, clearcoat: 0.4 });
const jointMat = new THREE.MeshStandardMaterial({ color: 0x30363d, roughness: 0.5 });
const ghostFree = new THREE.MeshStandardMaterial({ color: 0x3fb950, transparent: true, opacity: 0.3, depthWrite: false });
const ghostHit = new THREE.MeshStandardMaterial({ color: 0xf85149, transparent: true, opacity: 0.4, depthWrite: false });
const postMat = new THREE.MeshStandardMaterial({ color: 0x8b5a3c, roughness: 0.8 });
const postHit = new THREE.MeshStandardMaterial({ color: 0xf85149, emissive: 0x5c1010 });
const trailMat = new THREE.LineBasicMaterial({ color: 0x58a6ff });

const look = aoRenderer(renderer, scene, camera);
function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h);
  look.setSize(w, h);
  camera.aspect = w / Math.max(h, 1);
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

// ------------------------------------------------------------------ the robot

/** The current robot: reply of `urdf_load`, its drawn bodies and ghost. */
let robot = null;
let body = null, ghost = null, trail = null;
/** The drawn obstacles, one mesh per box of `boxes()`. */
let posts = [];
/** Boxes set by a capture tool (`__setBoxes`), in place of the post. */
let setBoxes = null;
let goal = null;
let current = null;

const frame = new THREE.Matrix4();
function setFrame(m, f) {
  // column-major 3x3, then the translation
  m.set(f[0], f[3], f[6], f[9], f[1], f[4], f[7], f[10], f[2], f[5], f[8], f[11], 0, 0, 0, 1);
  return m;
}

/** Groups, one per link frame, holding that link's collision bodies. */
function buildBodies(r, material, shadows) {
  const root = new THREE.Group();
  const groups = [];
  const n = r.joints.length + 1;
  for (let k = 0; k < n; k++) {
    const g = new THREE.Group();
    g.matrixAutoUpdate = false;
    root.add(g);
    groups.push(g);
  }
  const add = (link, mesh) => {
    mesh.castShadow = shadows;
    groups[Math.min(link, n - 1)].add(mesh);
  };
  for (const h of r.hulls) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(h.vertices, 3));
    geo.setIndex(h.faces);
    const flat = geo.toNonIndexed();
    flat.computeVertexNormals();
    add(h.link, new THREE.Mesh(flat, material));
  }
  if (!r.hulls.length) {
    for (const c of r.capsules) {
      const a = new THREE.Vector3(...c.a), b = new THREE.Vector3(...c.b);
      const len = a.distanceTo(b);
      const m = new THREE.Mesh(new THREE.CapsuleGeometry(c.r, len, 6, 16), material);
      m.position.copy(a).add(b).multiplyScalar(0.5);
      if (len > 1e-9) m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
      add(c.link, m);
    }
  }
  return { root, groups, chain: !r.hulls.length && !r.capsules.length };
}

/** Places `bodies` at configuration q; a sphere chain is redrawn along the frames. */
function pose(bodies, q, material) {
  const fk = call({ cmd: 'urdf_fk', q });
  fk.links.forEach((f, k) => {
    const g = bodies.groups[k];
    setFrame(g.matrix, f);
    g.matrixWorldNeedsUpdate = true;
  });
  if (bodies.chain) {
    if (bodies.line) bodies.root.remove(bodies.line);
    const pts = fk.links.map((f) => new THREE.Vector3(f[9], f[10], f[11]));
    pts.push(new THREE.Vector3(...fk.tool));
    const path = new THREE.CatmullRomCurve3(pts, false, 'chordal', 0);
    bodies.line = new THREE.Mesh(new THREE.TubeGeometry(path, 8 * pts.length, robot.link_radius, 12, false), material);
    bodies.line.castShadow = material === linkMat;
    bodies.root.add(bodies.line);
  }
  return fk;
}

function boxes() {
  if (setBoxes) return setBoxes;
  if (!robot) return [];
  const which = document.getElementById('obstacles').value;
  return which === 'post' ? [robot.post] : which === 'shelves' ? robot.shelves : [];
}

function drawPost() {
  for (const m of posts) scene.remove(m);
  posts = boxes().map(({ min: lo, max: hi }) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), postMat);
    m.position.set((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2);
    m.castShadow = m.receiveShadow = true;
    scene.add(m);
    return m;
  });
}

/** "the post", "shelf 2" or the name the planner gives. */
function obstacleName(o) {
  const which = document.getElementById('obstacles').value;
  if (setBoxes || !o.startsWith('box ')) return o;
  return which === 'post' ? 'the post' : `shelf ${Number(o.slice(4)) + 1}`;
}

/** Lights red the obstacles that `contacts` name. */
function lightPosts(contacts) {
  posts.forEach((m, i) => {
    m.material = contacts.some((c) => c.obstacle === `box ${i}`) ? postHit : postMat;
  });
}

function frameCamera(reach) {
  const r = Math.max(reach, 0.1);
  orbit.target.set(0.25 * r, 0, 0.35 * r);
  camera.position.set(1.9 * r, -1.6 * r, 1.3 * r);
  camera.near = r / 200;
  camera.far = r * 60;
  camera.updateProjectionMatrix();
  orbit.update();
  buildCell(r);
  sun.position.set(2 * r, 0.7 * r, 3 * r);
  sun.target.position.set(0.3 * r, 0, 0);
  const s = sun.shadow.camera;
  s.left = s.bottom = -2 * r;
  s.right = s.top = 2 * r;
  s.near = 0.1 * r;
  s.far = 8 * r;
  s.updateProjectionMatrix();
}

// ------------------------------------------------------------------ UI

const log = document.getElementById('log');
function say(text, cls = 'info') {
  const d = document.createElement('div');
  d.className = cls;
  d.textContent = text;
  log.prepend(d);
}
const status = document.getElementById('status');
function stats(rows) {
  const el = document.getElementById('stats');
  el.innerHTML = '';
  for (const [k, v] of rows) {
    const a = document.createElement('div');
    a.className = 'k';
    a.textContent = k;
    const b = document.createElement('div');
    b.className = 'v';
    b.textContent = v;
    el.append(a, b);
  }
}
let lastPlan = '';
function showStats() {
  if (!robot) return;
  const rows = [
    ['arm', `${robot.base} → ${robot.tip}`],
    ['joints', String(robot.joints.length)],
    ['collision', robot.model],
    ['self pairs', `${robot.pairs} (sampled, no SRDF)`],
    ['loaded in', `${robot.load_ms.toFixed(0)} ms`],
  ];
  if (lastPlan) rows.push(['last plan', lastPlan]);
  stats(rows);
}

function buildSliders() {
  const box = document.getElementById('sliders');
  box.innerHTML = '';
  robot.joints.forEach((j, i) => {
    const l = document.createElement('label');
    l.className = 'joint';
    const name = document.createElement('span');
    name.textContent = j.name;
    name.title = j.name;
    const s = document.createElement('input');
    s.type = 'range';
    s.min = j.lower;
    s.max = j.upper;
    s.step = (j.upper - j.lower) / 400;
    s.value = goal[i];
    s.addEventListener('input', () => {
      goal[i] = Number(s.value);
      showGoal();
    });
    l.append(name, s);
    box.append(l);
  });
}
function syncSliders() {
  document.querySelectorAll('#sliders input').forEach((s, i) => { s.value = goal[i]; });
}

function showGoal() {
  if (!robot) return;
  const hit = call({ cmd: 'urdf_check', q: goal, boxes: boxes() });
  const mat = hit.colliding ? ghostHit : ghostFree;
  ghost.root.traverse((o) => { if (o.isMesh) o.material = mat; });
  pose(ghost, goal, mat);
  lightPosts(hit.contacts);
  status.textContent = hit.colliding
    ? `goal collides: ${hit.contacts.map((c) => `${c.link} into ${obstacleName(c.obstacle)}`).join(', ')}`
    : '';
}

function install(r) {
  for (const o of [body, ghost]) if (o) scene.remove(o.root);
  if (trail) scene.remove(trail);
  trail = null;
  robot = r;
  body = buildBodies(r, linkMat, true);
  ghost = buildBodies(r, ghostFree, false);
  ghost.groups[0].visible = false; // the base does not move
  scene.add(body.root, ghost.root);
  frameCamera(r.reach);
  drawPost();
  current = r.mid.slice();
  try {
    current = call({ cmd: 'urdf_random', boxes: boxes(), seed: 1 }).q;
  } catch (e) { say(e.message, 'bad'); }
  goal = current.slice();
  try {
    goal = call({ cmd: 'urdf_random', boxes: boxes(), seed: 2 }).q;
  } catch (e) { /* keep the start */ }
  pose(body, current, linkMat);
  // frame what is drawn, not only where the tool can reach (a torso alone
  // reaches nowhere but is still half a metre tall)
  body.root.updateMatrixWorld(true);
  const drawn = new THREE.Box3().setFromObject(body.root);
  if (!drawn.isEmpty()) frameCamera(Math.max(r.reach, drawn.max.length(), drawn.min.length()));
  buildSliders();
  showGoal();
  document.getElementById('base').value = r.base;
  document.getElementById('tip').value = r.tip;
  document.getElementById('controls').hidden = false;
  document.getElementById('reload').disabled = false;
  lastPlan = '';
  showStats();
}

// ------------------------------------------------------------------ files

/** The dropped files: path → File. */
let files = new Map();

function addFile(path, file) {
  files.set(path.replace(/^\/+/, ''), file);
}

async function readEntry(entry, prefix = '') {
  if (entry.isFile) {
    const file = await new Promise((ok, bad) => entry.file(ok, bad));
    addFile(prefix + entry.name, file);
  } else if (entry.isDirectory) {
    const reader = entry.createReader();
    for (;;) {
      const batch = await new Promise((ok, bad) => reader.readEntries(ok, bad));
      if (!batch.length) break;
      for (const e of batch) await readEntry(e, `${prefix}${entry.name}/`);
    }
  }
}

function base64(buffer) {
  const bytes = new Uint8Array(buffer);
  let s = '';
  for (let i = 0; i < bytes.length; i += 0x8000) {
    s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000));
  }
  return btoa(s);
}

function urdfPaths() {
  return [...files.keys()].filter((p) => /\.(urdf|xml)$/i.test(p)).sort((a, b) => a.length - b.length);
}

async function filesChanged() {
  const sel = document.getElementById('urdfsel');
  const urdfs = urdfPaths();
  sel.innerHTML = '';
  for (const p of urdfs) {
    const o = document.createElement('option');
    o.value = o.textContent = p;
    sel.append(o);
  }
  sel.disabled = urdfs.length < 2;
  if (!urdfs.length) {
    say('no .urdf among the dropped files', 'bad');
    return;
  }
  document.getElementById('base').value = '';
  document.getElementById('tip').value = '';
  await loadSelected();
}

async function loadSelected() {
  const path = document.getElementById('urdfsel').value;
  const urdf = await files.get(path).text();
  // send only the meshes the URDF names (by file name), not the whole folder
  const named = new Set([...urdf.matchAll(/filename\s*=\s*"([^"]+)"/g)]
    .map((m) => m[1].split(/[\\/]/).pop().toLowerCase()));
  const meshes = {};
  for (const [p, f] of files) {
    if (named.has(p.split('/').pop().toLowerCase())) meshes[p] = base64(await f.arrayBuffer());
  }
  const dae = [...named].filter((n) => n.endsWith('.dae'));
  if (dae.length) say(`COLLADA meshes are not read (${dae.length}); the arm falls back to a sphere chain`, 'bad');
  load(urdf, meshes, path);
}

function load(urdf, meshes, name) {
  status.textContent = 'reading the URDF and its meshes…';
  setTimeout(() => {
    try {
      const t = performance.now();
      const r = call({
        cmd: 'urdf_load', urdf, files: meshes,
        base: document.getElementById('base').value.trim(),
        tip: document.getElementById('tip').value.trim(),
      });
      r.load_ms = performance.now() - t;
      install(r);
      say(`${name}: ${r.base} → ${r.tip}, ${r.joints.length} joints; ${r.model}`, 'ok');
      if (r.missing.length) say(`meshes not found among the files: ${r.missing.join(', ')}`, 'bad');
      if (r.joints.length < 3) {
        say(`only ${r.joints.length} joint(s) from ${r.base} to ${r.tip}: for a humanoid or a robot with several limbs, type the arm's base and tip links above and load again`, 'bad');
      }
      status.textContent = '';
    } catch (e) {
      status.textContent = '';
      say(`${name}: ${e.message}`, 'bad');
    }
  }, 20);
}

const drop = document.getElementById('drop');
for (const el of [drop, view]) {
  el.addEventListener('dragover', (e) => { e.preventDefault(); drop.classList.add('over'); });
  el.addEventListener('dragleave', () => drop.classList.remove('over'));
  el.addEventListener('drop', async (e) => {
    e.preventDefault();
    drop.classList.remove('over');
    files = new Map();
    const entries = [...e.dataTransfer.items].map((i) => i.webkitGetAsEntry && i.webkitGetAsEntry()).filter(Boolean);
    if (entries.length) {
      for (const en of entries) await readEntry(en);
    } else {
      for (const f of e.dataTransfer.files) addFile(f.name, f);
    }
    await filesChanged();
  });
}
document.getElementById('pickdir').onclick = () => document.getElementById('dirinput').click();
document.getElementById('pickfiles').onclick = () => document.getElementById('fileinput').click();
for (const id of ['dirinput', 'fileinput']) {
  document.getElementById(id).addEventListener('change', async (e) => {
    files = new Map();
    for (const f of e.target.files) addFile(f.webkitRelativePath || f.name, f);
    e.target.value = '';
    await filesChanged();
  });
}
document.getElementById('urdfsel').onchange = loadSelected;
document.getElementById('reload').onclick = () => {
  if (files.size) loadSelected();
  else document.getElementById('sample').onclick();
};
document.getElementById('sample').onclick = () => {
  files = new Map();
  const s = call({ cmd: 'urdf_sample' });
  load(s.urdf, {}, s.name);
};

// ------------------------------------------------------------------ planning

let playing = null;
function play(q, dt) {
  return new Promise((done) => {
    playing = { q, dt, t: 0, done };
  });
}

function drawTrail(points) {
  if (trail) scene.remove(trail);
  trail = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map((p) => new THREE.Vector3(...p))), trailMat);
  scene.add(trail);
}

function planTo(target, seed) {
  const t = performance.now();
  const r = call({ cmd: 'urdf_plan', start: current, goal: target, boxes: boxes(), seed });
  const ms = performance.now() - t;
  return { r, ms };
}

let busy = false;
document.getElementById('plan').onclick = async () => {
  if (busy || !robot) return;
  busy = true;
  try {
    const { r, ms } = planTo(goal, 1);
    lastPlan = `${ms.toFixed(1)} ms (${r.info.proposer}), ${r.info.duration_s.toFixed(1)} s motion`;
    showStats();
    say(`planned in ${ms.toFixed(1)} ms by ${r.info.proposer}`, 'ok');
    drawTrail(r.tool_path);
    await play(r.q, r.dt);
    current = goal.slice();
  } catch (e) {
    say(e.message, 'bad');
  }
  busy = false;
};
document.getElementById('randgoal').onclick = () => {
  if (!robot) return;
  try {
    goal = call({ cmd: 'urdf_random', boxes: boxes(), seed: Math.floor(Math.random() * 1e9) }).q;
    syncSliders();
    showGoal();
  } catch (e) { say(e.message, 'bad'); }
};
document.getElementById('tour').onclick = async () => {
  if (busy || !robot) return;
  busy = true;
  const times = [];
  let failed = 0;
  for (let i = 0; i < 20; i++) {
    try {
      goal = call({ cmd: 'urdf_random', boxes: boxes(), seed: 1000 + i }).q;
      syncSliders();
      showGoal();
      const { r, ms } = planTo(goal, i + 1);
      times.push(ms);
      status.textContent = `query ${i + 1}/20: ${ms.toFixed(1)} ms`;
      drawTrail(r.tool_path);
      await play(r.q, r.dt / 3);
      current = goal.slice();
    } catch (e) {
      failed++;
      say(`query ${i + 1}: ${e.message}`, 'bad');
    }
  }
  times.sort((a, b) => a - b);
  const med = times.length ? times[Math.floor(times.length / 2)] : 0;
  lastPlan = `20 queries: ${times.length} solved, median ${med.toFixed(1)} ms, slowest ${(times.at(-1) || 0).toFixed(1)} ms`;
  status.textContent = '';
  showStats();
  say(lastPlan, failed ? 'bad' : 'ok');
  busy = false;
};
document.getElementById('obstacles').onchange = () => {
  drawPost();
  // a start or goal inside the new obstacles: drawn again where they are free
  if (robot && call({ cmd: 'urdf_check', q: current, boxes: boxes() }).colliding) {
    try {
      current = call({ cmd: 'urdf_random', boxes: boxes(), seed: 1 }).q;
      pose(body, current, linkMat);
    } catch (e) { say(e.message, 'bad'); }
  }
  showGoal();
};
const speed = document.getElementById('speed');
speed.oninput = () => { document.getElementById('speedv').textContent = `${speed.value}×`; };

// ------------------------------------------------------------------ loop

const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const dt = clock.getDelta();
  if (playing && robot) {
    playing.t += dt * Number(speed.value);
    const i = Math.min(playing.q.length - 1, Math.floor(playing.t / playing.dt));
    pose(body, playing.q[i], linkMat);
    if (playing.onFrame) playing.onFrame(i);
    if (i >= playing.q.length - 1) {
      const p = playing;
      playing = null;
      p.done();
    }
  }
  orbit.update();
  look.render();
});

// for the capture tools (tools/urdf, tools/shelves): whether nothing is
// planning or playing
window.__idle = () => !busy && !playing;
window.__call = call;
window.__view = (pos, target) => {
  camera.position.set(...pos);
  orbit.target.set(...target);
  orbit.update();
};
/** Obstacles in place of the post (null: the post again). */
window.__setBoxes = (bs) => {
  setBoxes = bs;
  drawPost();
  if (robot) showGoal();
};
/** Puts the arm (and the goal ghost) at q. */
window.__setArm = (q, g = q) => {
  current = q.slice();
  goal = g.slice();
  pose(body, current, linkMat);
  syncSliders();
  ghost.root.visible = true;
  showGoal();
  status.className = '';
  if (trail) scene.remove(trail);
  trail = null;
};
/**
 * Replays any joint path, resampled so the joint that moves most turns
 * 1 rad/s, checked at every frame: what it goes through is named and lit.
 * Resolves to the frame count and the frames that collide.
 */
window.__replay = (way, label, color = 0x58a6ff) => {
  const q = [way[0]];
  for (let i = 1; i < way.length; i++) {
    const a = way[i - 1], b = way[i];
    const n = Math.max(1, Math.ceil(Math.max(...a.map((x, k) => Math.abs(b[k] - x))) / (1 / 30)));
    for (let k = 1; k <= n; k++) q.push(a.map((x, j) => x + ((b[j] - x) * k) / n));
  }
  const checks = q.map((x) => call({ cmd: 'urdf_check', q: x, boxes: boxes() }));
  if (trail) scene.remove(trail);
  trail = new THREE.Line(new THREE.BufferGeometry().setFromPoints(
    q.map((x) => new THREE.Vector3(...call({ cmd: 'urdf_fk', q: x }).tool))),
  new THREE.LineBasicMaterial({ color }));
  scene.add(trail);
  ghost.root.visible = false;
  const name = (c) => [...new Set(c.contacts.map((k) => k.link))].join(', ');
  return new Promise((done) => {
    playing = {
      q, dt: 1 / 30, t: 0,
      onFrame: (i) => {
        const c = checks[i];
        lightPosts(c.contacts);
        status.textContent = c.colliding ? `${label}: ${name(c)} through the shelf` : label;
        status.className = c.colliding ? 'bad' : '';
      },
      done: () => {
        current = q.at(-1).slice();
        done({ frames: q.length, colliding: checks.filter((c) => c.colliding).length });
      },
    };
  });
};

document.getElementById('loading').remove();
frameCamera(1);
// open with the sample, so there is something to plan at once
document.getElementById('sample').onclick();
