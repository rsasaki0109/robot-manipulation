// Interactive simulation: the robot_manipulation planner (WebAssembly,
// built from ../src) drives a Franka Panda, drawn from its visual meshes
// (panda_visual.glb; ?hulls draws the collision hulls the planner checks).
import * as THREE from 'three';
import { RoomEnvironment } from './vendor/three/RoomEnvironment.js';
import { OrbitControls } from './vendor/three/OrbitControls.js';
import { TransformControls } from './vendor/three/TransformControls.js';
import { GLTFLoader } from './vendor/three/GLTFLoader.js';
import { MeshoptDecoder } from './vendor/three/meshopt_decoder.module.js';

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

/** Two planning workers (their own planners, one per core), or null
 * where the browser has no workers or fewer than two cores. */
let plannerPool;
function planners() {
  if (plannerPool !== undefined) return plannerPool;
  plannerPool = null;
  if (typeof Worker === 'undefined' || (navigator.hardwareConcurrency || 1) < 2) return null;
  try {
    plannerPool = [0, 1].map(() => {
      const w = new Worker('planner.js');
      const waiting = new Map();
      let next = 0;
      w.onmessage = (e) => {
        const { id, reply } = e.data;
        const p = waiting.get(id);
        waiting.delete(id);
        if (reply.error) p.reject(new Error(reply.error));
        else p.resolve(reply);
      };
      return {
        ask(req) {
          return new Promise((resolve, reject) => {
            const id = next++;
            waiting.set(id, { resolve, reject });
            w.postMessage({ id, req });
          });
        },
      };
    });
  } catch {
    plannerPool = null;
  }
  return plannerPool;
}

/** Sends one request to the planner; throws its error. */
function call(req) {
  const bytes = enc.encode(JSON.stringify(req));
  const ptr = wasm.alloc(bytes.length);
  new Uint8Array(wasm.memory.buffer, ptr, bytes.length).set(bytes);
  const n = wasm.call(ptr, bytes.length);
  const reply = JSON.parse(dec.decode(new Uint8Array(wasm.memory.buffer, wasm.out_ptr(), n)));
  if (reply.error) throw new Error(reply.error);
  return reply;
}

const INIT = call({ cmd: 'init' });
const HOME = INIT.home;
const OPEN = INIT.open_m;
const TABLE = INIT.scenes[1].boxes[0];
const POST = INIT.scenes[1].boxes[1];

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
scene.fog = new THREE.Fog(scene.background, 3.6, 10);
const room = new RoomEnvironment();
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(room, 0.04).texture;
scene.environmentRotation.x = Math.PI / 2;
scene.environmentIntensity = 0.65;
room.dispose();
pmrem.dispose();
const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 30);
camera.up.set(0, 0, 1);
camera.position.set(1.75, -1.45, 1.15);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0.4, 0, 0.25);
orbit.enableDamping = true;
orbit.update();

const fillLight = new THREE.DirectionalLight(0xdceaff, 0.75);
fillLight.position.set(-2, -1, 1);
scene.add(fillLight);
const sun = new THREE.DirectionalLight(0xfffaf3, 2.5);
sun.position.set(2.4, 0.7, 3);
sun.target.position.set(0.4, 0, 0);
scene.add(sun.target);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 6 });
// Keep shadows close to thin fabric without self-shadowing the hulls.
sun.shadow.bias = -0.00008;
sun.shadow.normalBias = 0.001;
sun.shadow.camera.updateProjectionMatrix();
scene.add(sun);

const FLOOR_Z = -0.75;
function surfaceMap(size, paint) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  paint(c.getContext('2d'));
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

const epoxy = surfaceMap(512, (g) => {
  const img = g.createImageData(512, 512);
  let seed = 17;
  for (let i = 0; i < img.data.length; i += 4) {
    seed = (1664525 * seed + 1013904223) >>> 0;
    const grey = 185 + (seed >>> 27);
    img.data.fill(grey, i, i + 3);
    img.data[i + 3] = 255;
  }
  g.putImageData(img, 0, 0);
});
epoxy.wrapS = epoxy.wrapT = THREE.RepeatWrapping;
epoxy.repeat.set(20, 20);
// ---- the cell: a lab floor, a fenced work cell, walls with panels and lights
const floor = new THREE.Mesh(new THREE.PlaneGeometry(32, 32),
  new THREE.MeshStandardMaterial({ color: 0x6f7880, map: epoxy, roughness: 0.42 }));
floor.position.z = FLOOR_Z;
floor.receiveShadow = true;
scene.add(floor);

// the cell's floor mat and the yellow-and-black tape round it
const CELL = { x0: -0.95, x1: 2.3, y0: -1.95, y1: 1.75 };
const cellW = CELL.x1 - CELL.x0, cellD = CELL.y1 - CELL.y0;
const cellMid = [(CELL.x0 + CELL.x1) / 2, (CELL.y0 + CELL.y1) / 2];
const matTex = surfaceMap(512, (g) => {
  g.fillStyle = '#c4cad0';
  g.fillRect(0, 0, 512, 512);
  g.strokeStyle = 'rgba(70,80,90,0.18)';
  g.lineWidth = 2;
  for (let i = 0; i <= 512; i += 64) {
    g.beginPath(); g.moveTo(i, 0); g.lineTo(i, 512); g.stroke();
    g.beginPath(); g.moveTo(0, i); g.lineTo(512, i); g.stroke();
  }
});
matTex.wrapS = matTex.wrapT = THREE.RepeatWrapping;
matTex.repeat.set(cellW / 2, cellD / 2);
const mat = new THREE.Mesh(new THREE.PlaneGeometry(cellW, cellD),
  new THREE.MeshStandardMaterial({ color: 0xffffff, map: matTex, roughness: 0.6 }));
mat.position.set(cellMid[0], cellMid[1], FLOOR_Z + 0.002);
mat.receiveShadow = true;
scene.add(mat);
const hazard = surfaceMap(256, (g) => {
  g.fillStyle = '#f2c230';
  g.fillRect(0, 0, 256, 256);
  g.fillStyle = '#1b1d20';
  for (let i = -256; i < 512; i += 64) {
    g.beginPath(); g.moveTo(i, 0); g.lineTo(i + 32, 0); g.lineTo(i + 32 + 256, 256); g.lineTo(i + 256, 256); g.fill();
  }
});
hazard.wrapS = THREE.RepeatWrapping;
for (const [w, x, y, rot] of [
  [cellW + 0.1, cellMid[0], CELL.y0, 0], [cellW + 0.1, cellMid[0], CELL.y1, 0],
  [cellD + 0.1, CELL.x0, cellMid[1], Math.PI / 2], [cellD + 0.1, CELL.x1, cellMid[1], Math.PI / 2]]) {
  const t = hazard.clone();
  t.repeat.set(w / 0.1, 1);
  t.needsUpdate = true;
  const tape = new THREE.Mesh(new THREE.PlaneGeometry(w, 0.05),
    new THREE.MeshStandardMaterial({ map: t, roughness: 0.55 }));
  tape.position.set(x, y, FLOOR_Z + 0.004);
  tape.rotation.z = rot;
  tape.receiveShadow = true;
  scene.add(tape);
}

// a safety fence just outside the tape: black posts, rails and clear panels
const postMat = new THREE.MeshStandardMaterial({ color: 0x23272d, roughness: 0.45, metalness: 0.5 });
const panelMat = new THREE.MeshPhysicalMaterial({ color: 0xd8e6f0, transparent: true, opacity: 0.16,
  roughness: 0.08, metalness: 0, depthWrite: false, side: THREE.DoubleSide });
const FENCE_H = 1.9, FENCE_OUT = 0.12;
function fenceSide(a, b) {
  const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
  const n = Math.max(1, Math.round(len / 1.0));
  const dir = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
  const ang = Math.atan2(dir[1], dir[0]);
  for (let i = 0; i <= n; i++) {
    const p = [a[0] + dir[0] * len * i / n, a[1] + dir[1] * len * i / n];
    const post = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.035, FENCE_H), postMat);
    post.position.set(p[0], p[1], FLOOR_Z + FENCE_H / 2);
    post.castShadow = true;
    scene.add(post);
  }
  for (const z of [0.08, FENCE_H - 0.02, 1.05]) {
    const rail = new THREE.Mesh(new THREE.BoxGeometry(len, 0.022, 0.022), postMat);
    rail.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, FLOOR_Z + z);
    rail.rotation.z = ang;
    scene.add(rail);
  }
  const panel = new THREE.Mesh(new THREE.PlaneGeometry(len, FENCE_H - 0.12), panelMat);
  panel.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, FLOOR_Z + FENCE_H / 2 + 0.03);
  panel.rotation.set(Math.PI / 2, ang, 0, 'ZXY');
  panel.rotation.order = 'ZXY';
  panel.rotation.z = ang;
  scene.add(panel);
}
{
  const [x0, x1, y0, y1] = [CELL.x0 - FENCE_OUT, CELL.x1 + FENCE_OUT, CELL.y0 - FENCE_OUT, CELL.y1 + FENCE_OUT];
  fenceSide([x0, y0], [x0, y1]);
  fenceSide([x0, y1], [x1, y1]);
  fenceSide([x0, y0], [x1, y0]);
  fenceSide([x1, y0], [x1, y1]);
}

// Back-facing walls leave the work area visible when orbiting outside.
const wallTex = surfaceMap(512, (g) => {
  g.fillStyle = '#d3d9de';
  g.fillRect(0, 0, 512, 512);
  g.fillStyle = 'rgba(60,70,80,0.22)';
  for (let x = 0; x < 512; x += 128) g.fillRect(x, 0, 3, 512);
});
wallTex.wrapS = wallTex.wrapT = THREE.RepeatWrapping;
wallTex.repeat.set(7, 1);
const walls = new THREE.Mesh(new THREE.BoxGeometry(7, 8, 5),
  new THREE.MeshStandardMaterial({ color: 0xffffff, map: wallTex, roughness: 0.85, side: THREE.BackSide }));
walls.position.z = FLOOR_Z + 2.49;
scene.add(walls);
const skirting = new THREE.Mesh(new THREE.BoxGeometry(6.98, 7.98, 0.14),
  new THREE.MeshStandardMaterial({ color: 0x3b434b, side: THREE.BackSide }));
skirting.position.z = FLOOR_Z + 0.06;
scene.add(skirting);
// a band of light along the walls, and a darker dado below it
const ledMatWall = new THREE.MeshBasicMaterial({ color: 0xf4f8ff });
const dado = new THREE.Mesh(new THREE.BoxGeometry(6.97, 7.97, 1.0),
  new THREE.MeshStandardMaterial({ color: 0x8a96a1, roughness: 0.7, side: THREE.BackSide }));
dado.position.z = FLOOR_Z + 0.5;
scene.add(dado);
const strip = new THREE.Mesh(new THREE.BoxGeometry(6.96, 7.96, 0.05), new THREE.MeshBasicMaterial({ color: 0xf4f8ff, side: THREE.BackSide }));
strip.position.z = FLOOR_Z + 2.35;
scene.add(strip);

// beyond the fence: a parts rack against the back wall, and a tool cart
const rackMat = new THREE.MeshStandardMaterial({ color: 0x46505a, roughness: 0.5, metalness: 0.4 });
const binColors = [0x4b6b8c, 0x5d6873, 0x6f7a85, 0x4b6b8c];
function rack(x, y, rot) {
  const g = new THREE.Group();
  for (const sx of [-0.9, 0.9]) for (const sy of [-0.25, 0.25]) {
    const up = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 2.0), rackMat);
    up.position.set(sx, sy, 1.0);
    g.add(up);
  }
  let k = 0;
  for (const z of [0.3, 0.85, 1.4, 1.95]) {
    const shelf = new THREE.Mesh(new THREE.BoxGeometry(1.85, 0.55, 0.03),
      new THREE.MeshStandardMaterial({ color: 0x9aa4ad, roughness: 0.6, metalness: 0.3 }));
    shelf.position.set(0, 0, z);
    g.add(shelf);
    if (z > 1.9) continue;
    for (let i = 0; i < 5; i++) {
      const bin = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.42, 0.22),
        new THREE.MeshStandardMaterial({ color: binColors[(k++ * 7 + i) % 4], roughness: 0.55 }));
      bin.position.set(-0.72 + i * 0.36, 0.02, z + 0.125);
      g.add(bin);
    }
  }
  g.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  g.position.set(x, y, FLOOR_Z);
  g.rotation.z = rot;
  scene.add(g);
}
rack(-3.1, 1.6, Math.PI / 2);
rack(0.6, 3.6, 0);
rack(-1.6, -3.6, Math.PI);

const grid = new THREE.GridHelper(8, 32, 0x30363d, 0x22272e);
grid.rotation.x = Math.PI / 2;
grid.position.z = FLOOR_Z + 0.001;
grid.visible = false;
scene.add(grid);
// the arm's stand (drawn only: it is below the base): a square column on a
// bolted base plate, with a mounting plate under the arm
const standMat = new THREE.MeshStandardMaterial({ color: 0x3a4149, roughness: 0.38, metalness: 0.65 });
const plateMat = new THREE.MeshStandardMaterial({ color: 0x8e979f, roughness: 0.3, metalness: 0.85 });
const pedestal = new THREE.Group();
{
  const h = -FLOOR_Z;
  const column = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.22, h - 0.05), standMat);
  const foot = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.025), plateMat);
  foot.position.z = -h / 2 + 0.0125;
  const top = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.28, 0.02), plateMat);
  top.position.z = h / 2 - 0.01;
  pedestal.add(column, foot, top);
  for (const sx of [-0.2, 0.2]) for (const sy of [-0.2, 0.2]) {
    const bolt = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.012, 12), standMat);
    bolt.rotation.x = Math.PI / 2;
    bolt.position.set(sx, sy, -h / 2 + 0.03);
    pedestal.add(bolt);
  }
  pedestal.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
}
pedestal.position.z = FLOOR_Z / 2;
scene.add(pedestal);

const v3 = (a) => new THREE.Vector3(a[0], a[1], a[2]);

/** The world matrix of a 12-number frame (column-major rotation, then translation). */
function frameMatrix(f) {
  return new THREE.Matrix4().set(
    f[0], f[3], f[6], f[9],
    f[1], f[4], f[7], f[10],
    f[2], f[5], f[8], f[11],
    0, 0, 0, 1);
}

// ------------------------------------------------------------------ arm

const hullGeometry = INIT.hulls.map((h) => {
  // wind every triangle outward (the hull file does not fix an order)
  const v = h.vertices;
  const n = v.length / 3;
  const c = [0, 1, 2].map((k) => v.filter((_, i) => i % 3 === k).reduce((a, b) => a + b, 0) / n);
  const faces = h.faces.slice();
  for (let f = 0; f < faces.length; f += 3) {
    const [a, b, d] = [faces[f], faces[f + 1], faces[f + 2]].map((i) => v3([v[3 * i], v[3 * i + 1], v[3 * i + 2]]));
    const normal = b.clone().sub(a).cross(d.clone().sub(a));
    const out = a.clone().add(b).add(d).multiplyScalar(1 / 3).sub(v3(c));
    if (normal.dot(out) < 0) [faces[f + 1], faces[f + 2]] = [faces[f + 2], faces[f + 1]];
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  g.setIndex(faces);
  g.computeVertexNormals();
  return g;
});

// The Panda's visual meshes (tools/visual/panda_glb.py): nodes `LINK:CLASS:part`,
// in the chain link's frame, the fingers closed. Null if they do not load.
const SHOW_HULLS = new URLSearchParams(location.search).has('hulls');
const VISUAL = SHOW_HULLS ? null : await new GLTFLoader().setMeshoptDecoder(MeshoptDecoder)
  .loadAsync('panda_visual.glb')
  .then((gltf) => {
    gltf.scene.updateMatrixWorld(true);
    const parts = [];
    gltf.scene.traverse((o) => {
      if (!o.isMesh) return;
      // three.js drops the colons from node names: `0:white:link0` reads `0whitelink0`
      const NAME = /^(\d+):?(white|dark|red):?([a-z]+)/;
      let named = o;
      while (named && !NAME.test(named.name)) named = named.parent;
      if (!named) return;
      const [, link, cls, part] = NAME.exec(named.name);
      // gltfpack quantizes: unpack to floats, then bake in the node's transform
      const g = new THREE.BufferGeometry();
      for (const name of ['position', 'normal']) {
        const at = o.geometry.attributes[name];
        if (!at) continue;
        const out = new Float32Array(at.count * 3);
        for (let i = 0; i < at.count; i++) {
          out[3 * i] = at.getX(i); out[3 * i + 1] = at.getY(i); out[3 * i + 2] = at.getZ(i);
        }
        g.setAttribute(name, new THREE.BufferAttribute(out, 3));
      }
      g.setIndex(o.geometry.index);
      g.applyMatrix4(o.matrixWorld);
      if (!g.attributes.normal) g.computeVertexNormals();
      g.computeBoundingSphere();
      const side = part.startsWith('finger') ? Math.sign(g.boundingSphere.center.dot(v3(INIT.jaw_axis))) : 0;
      parts.push({ link: +link, cls, geometry: g, side });
    });
    return parts;
  })
  .catch((e) => { console.warn('visual meshes not loaded, drawing hulls', e); return null; });

class Arm {
  constructor(materials, { shadows = true, which = 1, visual = null } = {}) {
    this.which = which;
    this.links = [];
    this.fingers = [];
    this.group = new THREE.Group();
    const nLinks = Math.max(...INIT.hulls.map((h) => h.link)) + 1;
    for (let i = 0; i < nLinks; i++) {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      this.links.push(g);
      this.group.add(g);
    }
    if (visual && VISUAL) {
      for (const p of VISUAL) {
        const m = new THREE.Mesh(p.geometry, visual[p.cls] ?? visual.white);
        m.castShadow = shadows;
        m.receiveShadow = shadows;
        this.links[p.link].add(m);
        if (p.side !== 0) this.fingers.push({ mesh: m, side: p.side });
      }
    } else {
      INIT.hulls.forEach((h, k) => {
        const m = new THREE.Mesh(hullGeometry[k], materials(h));
        m.castShadow = shadows;
        m.receiveShadow = shadows;
        this.links[h.link].add(m);
        if (h.finger !== 0) this.fingers.push({ mesh: m, side: h.finger });
      });
    }
    scene.add(this.group);
    this.q = HOME.slice();
    this.opening = OPEN;
  }

  set(q, opening = this.opening) {
    const fk = call({ cmd: 'fk', q, arm: this.which });
    fk.links.forEach((f, i) => {
      if (this.links[i]) {
        this.links[i].matrix.copy(frameMatrix(f));
        this.links[i].matrixWorldNeedsUpdate = true;
      }
    });
    this.q = q.slice();
    this.opening = opening;
    // the meshes hold the fingers closed: slide them apart
    const axis = v3(INIT.jaw_axis);
    for (const f of this.fingers) f.mesh.position.copy(axis).multiplyScalar(f.side * opening / 2);
    this.tool = frameMatrix(fk.tool);
  }

  set visible(v) { this.group.visible = v; }
}

const linkMat = new THREE.MeshPhysicalMaterial({
  color: 0xf3f4f5, roughness: 0.36, metalness: 0.09, clearcoat: 0.28, clearcoatRoughness: 0.24,
});
const darkMat = new THREE.MeshStandardMaterial({ color: 0x202329, roughness: 0.46, metalness: 0.18 });
const ledMat = new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0x58a6ff, emissiveIntensity: 1.4, roughness: 0.3 });
const pandaLook = { white: linkMat, dark: darkMat, red: ledMat };
const arm = new Arm((h) => (h.name.includes('hand') || h.link === 7 ? darkMat : linkMat), { visual: pandaLook });
arm.set(HOME);

// the second arm, across the table (Cloth tab only)
const arm2 = new Arm((h) => (h.name.includes('hand') || h.link === 7 ? darkMat : linkMat), { which: 2, visual: pandaLook });
arm2.set(HOME);
arm2.visible = false;

const ghostMat = new THREE.MeshStandardMaterial({ color: 0x3fb950, transparent: true, opacity: 0.28,
  depthWrite: false, flatShading: true });
const ghost = new Arm(() => ghostMat, { shadows: false });
ghost.visible = false;

// ------------------------------------------------------------------ UI helpers

const $ = (id) => document.getElementById(id);
const statusEl = $('status');
const logEl = $('log');
function log(text, cls = '') {
  const d = document.createElement('div');
  d.textContent = text;
  if (cls) d.className = cls;
  logEl.prepend(d);
  while (logEl.children.length > 60) logEl.lastChild.remove();
}
function stats(rows) {
  $('stats').innerHTML = rows.map(([k, v]) => `<span class="k">${k}</span><span class="v">${v}</span>`).join('');
}
const pct = (p) => `${Math.round(100 * p)}%`;
const cm = (m) => `${(100 * m).toFixed(1)} cm`;
const nextFrame = () => new Promise((r) => requestAnimationFrame(() => setTimeout(r, 0)));

let busy = false;
function setBusy(b) {
  busy = b;
  document.querySelectorAll('#panel section button, #tabs button').forEach((el) => {
    if (el.id !== 'delbox') el.disabled = b;
  });
  if (!b) $('delbox').disabled = !selected;
}

// ------------------------------------------------------------------ playback

let speed = 1;
$('speed').addEventListener('input', (e) => {
  speed = +e.target.value;
  $('speedv').textContent = `${speed}×`;
});
let playing = null;

/** Plays motion segments (joint samples at 30 Hz); `obj` follows their object poses. */
function play(segments, obj = null) {
  return new Promise((resolve) => {
    playing = { segments, obj, seg: 0, t: 0, resolve };
  });
}

function stepPlayback(dt) {
  const p = playing;
  if (!p) return;
  p.t += dt * 30 * speed;
  while (p.seg < p.segments.length) {
    const s = p.segments[p.seg];
    if (p.t < s.q.length) break;
    p.t -= s.q.length;
    p.seg += 1;
  }
  if (p.seg >= p.segments.length) {
    const last = p.segments.at(-1);
    if (last) applySample(last, last.q.length - 1, p.obj);
    playing = null;
    statusEl.textContent = '';
    p.resolve();
    return;
  }
  const s = p.segments[p.seg];
  statusEl.textContent = s.label;
  applySample(s, Math.min(s.q.length - 1, Math.floor(p.t)), p.obj);
}

let handMesh = null; // the hand of the Plan tab, moved by samples that carry it
function applySample(s, i, obj) {
  const k = s.q.length > 1 ? (i + 1) / s.q.length : 1;
  if (s.hand && handMesh && s.hand[i]) handMesh.position.fromArray(s.hand[i]);
  arm.set(s.q[i], s.o ? s.o[i] : s.opening[0] + (s.opening[1] - s.opening[0]) * k);
  if (s.q2) arm2.set(s.q2[i], s.o2 ? s.o2[i] : s.opening2[0] + (s.opening2[1] - s.opening2[0]) * k);
  if (obj && s.object && s.object[i]) {
    const o = s.object[i];
    obj.position.set(o[0], o[1], o[2]);
    obj.quaternion.set(o[3], o[4], o[5], o[6]);
  }
}

// ------------------------------------------------------------------ boxes

const obstacleMat = new THREE.MeshStandardMaterial({ color: 0x8b5a3c, roughness: 0.8 });
const tableMat = new THREE.MeshStandardMaterial({ color: 0xd2cec3, roughness: 0.48 });
const aluminium = new THREE.MeshStandardMaterial({ color: 0xcad1d7, roughness: 0.32, metalness: 0.76 });
// Box side UVs run along the extrusion, so one strip describes all four slots.
const profile = new THREE.MeshStandardMaterial({
  metalness: 0.72, roughness: 0.38,
  map: surfaceMap(128, (g) => {
    g.fillStyle = '#cbd1d5';
    g.fillRect(0, 0, 128, 128);
    g.fillStyle = '#ffffff';
    g.fillRect(48, 0, 32, 128);
    g.fillStyle = '#343941';
    g.fillRect(52, 0, 24, 128);
  }),
});
const unitBox = new THREE.BoxGeometry(1, 1, 1);

function boxMesh(b, mat, editable) {
  const m = new THREE.Mesh(unitBox, mat);
  m.position.copy(v3(b.min).add(v3(b.max)).multiplyScalar(0.5));
  m.scale.copy(v3(b.max).sub(v3(b.min)));
  m.castShadow = m.receiveShadow = true;
  m.userData.editable = editable;
  return m;
}
function boxOf(m) {
  const h = new THREE.Vector3(Math.abs(m.scale.x), Math.abs(m.scale.y), Math.abs(m.scale.z)).multiplyScalar(0.5);
  return { min: m.position.clone().sub(h).toArray(), max: m.position.clone().add(h).toArray() };
}
const isTable = (b) => b.max[2] <= 0.0001 && b.max[0] - b.min[0] > 0.5;

// table legs (drawn only)
function tableLegs(box = TABLE) {
  const g = new THREE.Group();
  const edge = new THREE.Mesh(unitBox, aluminium);
  edge.scale.copy(v3(box.max).sub(v3(box.min)));
  edge.scale.z = 0.008;
  edge.position.copy(v3(box.max).add(v3(box.min)).multiplyScalar(0.5));
  edge.position.z = box.min[2] - 0.004;
  edge.receiveShadow = true;
  g.add(edge);
  for (const x of [box.min[0] + 0.05, box.max[0] - 0.05])
    for (const y of [box.min[1] + 0.05, box.max[1] - 0.05]) {
      const leg = new THREE.Mesh(unitBox, profile);
      leg.scale.set(0.05, 0.05, box.min[2] - FLOOR_Z);
      leg.position.set(x, y, (box.min[2] + FLOOR_Z) / 2);
      leg.castShadow = leg.receiveShadow = true;
      g.add(leg);
    }
  return g;
}

// ------------------------------------------------------------------ editing

const transform = new TransformControls(camera, renderer.domElement);
transform.setSize(0.75);
scene.add(transform.getHelper());
transform.addEventListener('dragging-changed', (e) => { orbit.enabled = !e.value; });
let selected = null;

function select(m) {
  selected = m;
  if (m) transform.attach(m);
  else transform.detach();
  $('delbox').disabled = !m || busy;
}

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (mode !== 'plan' || !selected || !selected.userData.editable) return;
  if (e.key === 'r' || e.key === 'R') transform.setMode('scale');
  if (e.key === 't' || e.key === 'T') transform.setMode('translate');
});

// click (not drag) detection on the canvas
const raycaster = new THREE.Raycaster();
let downAt = null;
renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', (e) => {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
  if (transform.dragging) return;
  const r = renderer.domElement.getBoundingClientRect();
  const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  raycaster.setFromCamera(ndc, camera);
  modes[mode].click?.(raycaster);
});

// ------------------------------------------------------------------ modes

let mode = 'plan';
const modes = {};

// ---- Plan
{
  const group = new THREE.Group();
  scene.add(group);
  let meshes = [];
  let seed = 1;
  let ghostQ = null;
  let pathLine = null;
  let benchLines = null; // the paths of the last in-page benchmark

  const goal = new THREE.Group();
  {
    const m = new THREE.MeshStandardMaterial({ color: 0x3fb950, emissive: 0x1a5c26, roughness: 0.4 });
    const palm = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.02, 0.02), m);
    palm.position.z = 0.06;
    const f1 = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.02, 0.05), m);
    f1.position.set(0.04, 0, 0.03);
    const f2 = f1.clone();
    f2.position.x = -0.04;
    const stem = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.06), m);
    stem.rotation.x = Math.PI / 2;
    stem.position.z = 0.1;
    goal.add(palm, f1, f2, stem);
    goal.position.set(0.55, 0.3, 0.25);
  }
  group.add(goal);

  const sceneSel = $('scene');
  for (const s of INIT.scenes) {
    sceneSel.add(new Option(s.poses ? `${s.name} (narrow, hard)` : s.name.replace('_', ' + '), s.name));
  }
  // A hard scene has tool positions to reach, the hand level: the arm
  // starts at one, the goal is another; Random goal picks another.
  let preset = null;
  let poseIdx = 0;
  const HARD_VIEWS = {
    cubbies: { pos: [-0.55, -1.25, 1.05], target: [0.62, 0.0, 0.36] },
  };
  const cabinetMat = new THREE.MeshStandardMaterial({ color: 0xe9e4da, roughness: 0.55 });
  const presetIk = (k, seed) => call({ cmd: 'ik', pos: preset.poses[k], approach: preset.approach,
    closing: preset.closing, seed, level_near: true });
  const goalIk = (seed) => (preset
    ? call({ cmd: 'ik', pos: goal.position.toArray(), approach: preset.approach, closing: preset.closing, seed,
      level_near: true })
    : call({ cmd: 'ik', pos: goal.position.toArray(), yaw: yaw(), seed }));
  function orientGoal() {
    if (!preset) { goal.rotation.set(0, 0, yaw()); return; }
    // the marker's closing axis is its x, its approach its -z
    const x = v3(preset.closing), z = v3(preset.approach).negate();
    goal.setRotationFromMatrix(new THREE.Matrix4().makeBasis(x, z.clone().cross(x), z));
  }
  sceneSel.value = 'table_post';

  // a hand resting in the workspace (drawn as the sphere the planner sees)
  handMesh = new THREE.Mesh(new THREE.SphereGeometry(0.06, 32, 16),
    new THREE.MeshStandardMaterial({ color: 0xf0b48a, roughness: 0.6 }));
  handMesh.castShadow = true;
  handMesh.visible = false;
  handMesh.userData.editable = false;
  group.add(handMesh);
  const handOn = () => $('handon').checked;
  let handHome = null; // where the user left the hand (it is put back after a take)

  function loadScene(name) {
    for (const m of meshes) group.remove(m);
    if (benchLines) { group.remove(benchLines); benchLines = null; }
    select(null);
    const s = INIT.scenes.find((x) => x.name === name);
    meshes = s.boxes.map((b) => boxMesh(b, isTable(b) ? tableMat : obstacleMat, !isTable(b)));
    for (const m of meshes) group.add(m);
    legs.visible = s.boxes.some(isTable);
    goal.visible = true;
    preset = s.poses ? s : null;
    if (preset) {
      // looking past the arm into the openings
      const v = HARD_VIEWS[s.name];
      if (v) { camera.position.set(...v.pos); orbit.target.set(...v.target); orbit.update(); }
      for (const m of meshes) if (!isTable(boxOf(m))) m.material = cabinetMat;
      try {
        const q = presetIk(s.start, HOME).q;
        arm.set(q, OPEN);
      } catch (e) { /* leave the arm where it is */ }
      poseIdx = s.goal;
      goal.position.fromArray(s.poses[poseIdx]);
      ghostQ = null;
    }
    updateGhost();
  }
  const legs = tableLegs();
  group.add(legs);

  const boxes = () => meshes.map(boxOf);
  const yaw = () => (+$('yaw').value * Math.PI) / 180;

  // what the planner says is in the way: named, and lit red in the scene
  const blameMat = new THREE.MeshStandardMaterial({ color: 0xf85149, emissive: 0x5c1010, transparent: true, opacity: 0.8 });
  let blamed = [];
  const boxName = (k) => (meshes[k] && isTable(boxOf(meshes[k])) ? 'the table' : `obstacle ${k}`);
  const plain = (text) => text.replace(/box (\d+)/g, (_, k) => boxName(+k)).replace(/panda_/g, '');
  function blame(contacts) {
    for (const m of blamed) m.material = m.userData.ownMat;
    blamed = [];
    for (const c of contacts || []) {
      const k = /^box (\d+)$/.exec(c.obstacle);
      const m = k && meshes[+k[1]];
      if (m && !blamed.includes(m)) {
        m.userData.ownMat = m.material;
        m.material = blameMat;
        blamed.push(m);
      }
    }
  }
  const contactText = (cs) => cs.slice(0, 2).map((c) => plain(`${c.link} into ${c.obstacle}`)).join(', ');

  let pending = false;
  function updateGhost() {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => {
      pending = false;
      orientGoal();
      try {
        const r = goalIk(ghostQ ?? arm.q);
        ghostQ = r.q;
        const c = call({ cmd: 'check', q: ghostQ, boxes: boxes() });
        ghost.set(ghostQ, OPEN);
        ghost.visible = true;
        ghostMat.color.set(c.colliding ? 0xf85149 : 0x3fb950);
        statusEl.textContent = c.colliding ? `goal in collision: ${contactText(c.contacts)}` : '';
        blame(c.colliding ? c.contacts : []);
        ghostQ = c.colliding ? null : ghostQ;
      } catch (err) {
        ghostQ = null;
        ghost.visible = false;
        blame([]);
        statusEl.textContent = 'goal out of reach';
      }
    });
  }

  transform.addEventListener('objectChange', () => {
    if (mode !== 'plan') return;
    if (selected === handMesh) { handHome = handMesh.position.clone(); return; }
    if (selected && selected !== goal) {
      // keep boxes above the floor and non-degenerate
      selected.scale.set(Math.max(0.02, Math.abs(selected.scale.x)), Math.max(0.02, Math.abs(selected.scale.y)),
        Math.max(0.02, Math.abs(selected.scale.z)));
    }
    updateGhost();
  });

  async function planTo(goalQ) {
    setBusy(true);
    statusEl.textContent = 'planning…';
    await nextFrame();
    const t0 = performance.now();
    try {
      if (handOn()) {
        handHome = handHome ?? handMesh.position.clone();
        handMesh.position.copy(handHome);
        const leave = +$('handleave').value;
        const r = call({ cmd: 'plan_hand', start: arm.q, goal: goalQ, boxes: boxes(), seed: seed++,
          hand: { pos: handHome.toArray(), leave_s: leave, actual_leave_s: +$('handreal').value, radius: 0.06 },
          around: $('handaround').checked, replan: $('handreplan').checked });
        lastBlind = r.info.blind ? { start: arm.q.slice(), ...r.info.blind } : null;
        const ms = performance.now() - t0;
        if (pathLine) group.remove(pathLine);
        if (benchLines) { group.remove(benchLines); benchLines = null; }
        pathLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(r.tool_path.map(v3)),
          new THREE.LineBasicMaterial({ color: 0x58a6ff }));
        group.add(pathLine);
        const b = r.info.blind;
        const blind = !b ? 'no plan'
          : b.hits_hand_at_s == null ? `misses it (${b.duration_s.toFixed(2)} s)`
            : `hits it at ${b.hits_hand_at_s.toFixed(2)} s`;
        const real = +$('handreal').value;
        const reps = r.info.replans;
        const kept = r.info.kept;
        const touched = r.info.closest_m <= 0;
        stats([
          ['hand', `forecast to rest ${leave} s${real !== leave ? `; really ${real} s` : ''}, then it withdraws`],
          ['planning time', `${ms.toFixed(1)} ms, every plan`],
          ['route', r.info.proposer === 'forecast_detour' ? 'around where the hand will be' : 'the straight path, timed to the hand'],
          ['with the forecast', `${r.info.wait_s > 0 ? `waits ${r.info.wait_s.toFixed(1)} s, ` : ''}arrives at ${r.info.duration_s.toFixed(2)} s`],
          ...(real !== leave ? [
            ['replanned', reps.length ? `${reps.length}× (${reps.map((e) => `${e.t_s.toFixed(2)} s${e.proposer ? '' : ' holds'}`).join(', ')})` : (touched || !$('handreplan').checked ? 'off' : 'not needed')],
            ['first plan kept', kept && kept.hits_hand_at_s != null ? `hits it at ${kept.hits_hand_at_s.toFixed(2)} s` : 'stays clear'],
            ['arrived', r.info.arrived_s != null ? `${r.info.arrived_s.toFixed(2)} s` : 'not yet'],
          ] : []),
          ['closest to the hand', touched ? 'touches it!' : cm(r.info.closest_m)],
          ['planned blind to it', blind],
          ['pace', "a real cell's joint speeds; the hand keeps its own clock"],
        ]);
        if (r.info.proposer !== 'forecast_detour' && r.info.around_failed) log(`no way around: ${r.info.around_failed}`, 'info');
        log(`around the hand: ${r.info.wait_s > 0 ? `waited ${r.info.wait_s.toFixed(1)} s` : 'no wait'}, closest ${cm(r.info.closest_m)}; blind: ${blind}`, 'ok');
        select(null);
        const label = r.info.proposer === 'forecast_detour' ? 'going around the hand'
          : r.info.wait_s > 0 ? 'timed to the hand: waits for it' : 'clear of the hand';
        // one segment per plan: the label says what the arm is doing
        const cuts = reps.map((e) => ({ at: Math.min(r.q.length, Math.round(e.t_s * 30)), e }));
        const segs = [];
        let from = 0, lab = label;
        for (const c of [...cuts, { at: r.q.length, e: null }]) {
          if (c.at > from) segs.push({ label: lab, q: r.q.slice(from, c.at), opening: [OPEN, OPEN], object: null, hand: r.hand.slice(from, c.at) });
          if (c.e) {
            from = Math.max(from, c.at);
            lab = c.e.proposer == null ? 'the hand is still there: no plan yet, holds still'
              : `the hand is not where forecast: replanned (${c.e.proposer === 'forecast_detour' ? 'around it' : `expects it gone at ${c.e.hand_leaves_s.toFixed(1)} s`})`;
          }
        }
        if (touched && kept && kept.hits_hand_at_s != null) {
          // played into the hand: it turns red where they meet
          log(`the arm touches the hand at ${kept.hits_hand_at_s.toFixed(2)} s: replanning is off`, 'bad');
          const k = Math.min(r.q.length, Math.round(kept.hits_hand_at_s * 30));
          const m = handMesh.material, was = m.color.getHex();
          await play([{ ...segs[0], q: r.q.slice(0, k), hand: r.hand.slice(0, k) }]);
          m.color.set(0xf85149);
          await play([{ ...segs[0], label: 'touching the hand', q: r.q.slice(k), hand: r.hand.slice(k) }]);
          m.color.setHex(was);
        } else {
          await play(segs);
        }
        await new Promise((res) => setTimeout(res, 400));
        handMesh.position.copy(handHome);
        select(goal);
        updateGhost();
        setBusy(false);
        $('handblind').disabled = !lastBlind;
        return;
      }
      // a hard scene: out of where the hand is, across, and in, the hand level
      const r = preset
        ? call({ cmd: 'plan_reach', start: arm.q, pos: goal.position.toArray(), approach: preset.approach,
          closing: preset.closing, boxes: boxes(), seed: seed++ })
        : call({ cmd: 'plan', start: arm.q, goal: goalQ, boxes: boxes(), seed: seed++ });
      const ms = performance.now() - t0;
      if (pathLine) group.remove(pathLine);
      if (benchLines) { group.remove(benchLines); benchLines = null; }
      pathLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(r.tool_path.map(v3)),
        new THREE.LineBasicMaterial({ color: 0x58a6ff }));
      group.add(pathLine);
      stats([
        ['planner', preset ? (r.info.proposer === 'one transit' ? 'one planned transit' : 'straight out, across, straight in')
          : r.info.proposer === 'direct_joint' ? 'straight joint path' : 'RRT-Connect + shortcuts'],
        ['planning time', `${ms.toFixed(1)} ms (in your browser)`],
        ['joint path', `${r.info.path_rad.toFixed(2)} rad${r.info.waypoints ? ` · ${r.info.waypoints} waypoints` : ''}`],
        ['duration', `${r.info.duration_s.toFixed(2)} s at a real cell's pace`],
        ['collision check', 'continuous: every edge certified, not sampled'],
      ]);
      log(`planned in ${ms.toFixed(1)} ms (${r.info.proposer})`, 'ok');
      await play([{ label: 'moving', q: r.q, opening: [OPEN, OPEN], object: null }]);
      updateGhost();
    } catch (err) {
      // not just "failed": what is in the way, lit in the scene
      const msg = plain(err.message);
      log(msg, 'bad');
      statusEl.textContent = msg;
      try {
        const d = call({ cmd: 'diagnose', start: arm.q, goal: goalQ, boxes: boxes() });
        blame([...d.start, ...d.goal, ...d.straight.flatMap((b) => b.contacts)]);
      } catch (_) { /* the message is enough */ }
    }
    setBusy(false);
  }

  $('plan').onclick = () => {
    if (!ghostQ) return log(statusEl.textContent || 'the goal is unreachable or in collision', 'bad');
    planTo(ghostQ);
  };
  $('home').onclick = () => planTo(HOME);
  // for the comparison capture (tools/moveit): a query's boxes, and any
  // planner's joint path replayed at one pace, lit where it collides
  window.__setBoxes = (bs) => {
    blame([]);
    for (const m of meshes) group.remove(m);
    meshes = bs.map((b) => boxMesh(b, isTable(b) ? tableMat : obstacleMat, !isTable(b)));
    for (const m of meshes) group.add(m);
    legs.visible = bs.some(isTable);
    ghost.visible = false;
    goal.visible = false;
    select(null);
  };
  window.__replay = async (way, label, color = 0x58a6ff) => {
    // resampled so the joint that moves most turns 1 rad/s
    const q = [way[0]];
    for (let i = 1; i < way.length; i++) {
      const a = way[i - 1], b = way[i];
      const n = Math.max(1, Math.ceil(Math.max(...a.map((x, k) => Math.abs(b[k] - x))) / (1 / 30)));
      for (let k = 1; k <= n; k++) q.push(a.map((x, j) => x + ((b[j] - x) * k) / n));
    }
    if (pathLine) group.remove(pathLine);
    pathLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(
      q.map((x) => v3(call({ cmd: 'fk', q: x }).tool.slice(9, 12)))),
    new THREE.LineBasicMaterial({ color }));
    group.add(pathLine);
    blame([]);
    // one segment per run of free or colliding samples
    const segs = [];
    let hits = 0, first = null;
    for (const x of q) {
      const c = call({ cmd: 'check', q: x, boxes: boxes() });
      const text = c.colliding ? `${label}: ${contactText(c.contacts)} — through it` : label;
      if (c.colliding) {
        hits++;
        first = first ?? { at: q.indexOf(x), what: contactText(c.contacts), contacts: c.contacts };
      }
      const last = segs.at(-1);
      if (last && last.label === text) last.q.push(x);
      else segs.push({ label: text, q: [x], opening: [OPEN, OPEN], object: null, contacts: c.contacts });
    }
    for (const sg of segs) {
      if (sg.contacts.length) blame(sg.contacts);
      await play([sg]);
    }
    return { frames: q.length, colliding: hits, first };
  };
  // for scripted captures and checks
  window.__setGoal = (x, y, z) => { goal.position.set(x, y, z); ghostQ = null; updateGhost(); };
  window.__view = (pos, target) => { camera.position.set(...pos); orbit.target.set(...target); orbit.update(); };
  window.__setArm = (q = HOME) => { arm.set(q, OPEN); ghostQ = null; updateGhost(); };
  $('handon').onchange = () => {
    handMesh.visible = handOn();
    if (handOn()) {
      // a goal near the gripper leaves no room for a hand between: move it
      // across the table
      const tip = new THREE.Vector3().setFromMatrixPosition(arm.tool);
      if (tip.distanceTo(goal.position) < 0.6) {
        goal.position.set(0.45, tip.y > 0 ? -0.4 : 0.4, 0.3);
        goal.rotation.set(0, 0, yaw());
        const r = call({ cmd: 'ik', pos: goal.position.toArray(), yaw: yaw(), seed: arm.q });
        ghostQ = call({ cmd: 'check', q: r.q, boxes: boxes() }).colliding ? null : r.q;
        updateGhost();
      }
      // where the gripper passes halfway along the straight joint path
      if (ghostQ) {
        const mid = arm.q.map((x, i) => 0.5 * (x + ghostQ[i]));
        handMesh.position.setFromMatrixPosition(frameMatrix(call({ cmd: 'fk', q: mid }).tool));
      } else {
        handMesh.position.setFromMatrixPosition(arm.tool).lerp(goal.position, 0.5);
      }
      handMesh.position.z = Math.max(0.1, handMesh.position.z);
      handHome = handMesh.position.clone();
      select(handMesh);
      log('drag the hand; it is forecast to rest, then withdraw away from the arm', 'info');
    } else if (selected === handMesh) select(goal);
  };
  // the last hand plan's blind twin: played from the same start, up to
  // where it would hit the hand (which turns red there)
  let lastBlind = null;
  $('handblind').onclick = async () => {
    if (!lastBlind) return;
    const b = lastBlind;
    setBusy(true);
    select(null);
    const leave = +$('handleave').value;
    arm.set(b.start, OPEN);
    handMesh.position.copy(handHome);
    await play([{ label: 'planned blind to the hand', q: b.q, opening: [OPEN, OPEN], object: null, hand: b.hand }]);
    if (b.hits_hand_at_s != null) {
      const m = handMesh.material;
      const was = m.color.getHex();
      m.color.set(0xf85149);
      statusEl.textContent = `hits the hand at ${b.hits_hand_at_s.toFixed(2)} s`;
      log(`blind to the hand: hits it at ${b.hits_hand_at_s.toFixed(2)} s (it rests until ${leave} s)`, 'bad');
      await new Promise((res) => setTimeout(res, 1500));
      m.color.setHex(was);
      statusEl.textContent = '';
    }
    setBusy(false);
    $('handblind').disabled = false;
  };
  $('handleave').oninput = (e) => {
    $('handleavev').textContent = `${e.target.value} s`;
    // the hand really does as forecast unless told otherwise
    $('handreal').value = e.target.value;
    $('handrealv').textContent = `${e.target.value} s`;
  };
  $('handreal').oninput = (e) => { $('handrealv').textContent = `${e.target.value} s`; };

  // In-page benchmark: random free start/goal pairs in the scene as it is,
  // each planned by the library's default pipeline (only that call timed),
  // then every path checked apart from the planner, every 0.01 rad.
  $('bench').onclick = async () => {
    const N = 100;
    setBusy(true);
    if (benchLines) group.remove(benchLines);
    if (pathLine) { group.remove(pathLine); pathLine = null; }
    benchLines = new THREE.Group();
    group.add(benchLines);
    const scene = boxes();
    const runs = [];
    let failed = 0;
    let least = Infinity;
    let measured = 0;
    const base = Math.floor(Math.random() * 1e9);
    for (let i = 0; i < N; i++) {
      try {
        const pair = call({ cmd: 'bench_pair', boxes: scene, seed: base + 2 * i });
        const t0 = performance.now();
        const r = call({ cmd: 'bench_plan', start: pair.start, goal: pair.goal, boxes: scene, seed: base + 2 * i + 1 });
        const ms = performance.now() - t0;
        const c = call({ cmd: 'path_clearance', waypoints: r.waypoints, boxes: scene });
        least = Math.min(least, c.clearance_m);
        measured += c.measured;
        const rrt = r.proposer !== 'direct_joint';
        runs.push({ ms, rrt });
        benchLines.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(c.tool_path.map(v3)),
          new THREE.LineBasicMaterial({ color: rrt ? 0xf0883e : 0x58a6ff, transparent: true, opacity: 0.45 })));
      } catch (err) {
        failed++;
      }
      if (i % 5 === 4) {
        statusEl.textContent = `benchmark: ${i + 1} / ${N}`;
        await nextFrame();
      }
    }
    statusEl.textContent = '';
    const q = (xs, p) => {
      if (!xs.length) return NaN;
      const s = [...xs].sort((a, b) => a - b);
      return s[Math.min(s.length - 1, Math.floor(p * s.length))];
    };
    const all = runs.map((r) => r.ms);
    const blocked = runs.filter((r) => r.rrt).map((r) => r.ms);
    const f = (x) => (Number.isFinite(x) ? `${x.toFixed(1)} ms` : '–');
    stats([
      ['solved', `${runs.length} / ${N}`],
      ['median · p95', `${f(q(all, 0.5))} · ${f(q(all, 0.95))}`],
      ['straight path blocked', `${blocked.length} queries: median ${f(q(blocked, 0.5))}`],
      ['least clearance', runs.length ? `${(1000 * least).toFixed(2)} mm over ${measured.toLocaleString()} poses` : '–'],
      ['verdict', runs.length && least > 0 ? 'every path collision-free' : (runs.length ? 'a path touches!' : '–')],
      ['MoveIt 2 (native)', 'median ~12 ms · p95 26–31 ms; this page runs WebAssembly'],
    ]);
    plotBench(runs);
    log(`benchmark: ${runs.length}/${N} solved, median ${f(q(all, 0.5))}, least clearance ${(1000 * least).toFixed(2)} mm`,
      runs.length && least > 0 ? 'ok' : 'bad');
    if (failed) log(`${failed} queries without a path`, 'bad');
    setBusy(false);
  };

  // planning times as a dot strip on a log axis, the median marked
  function plotBench(runs) {
    const el = $('benchplot');
    el.hidden = !runs.length;
    if (!runs.length) return;
    const W = 300, H = 56, L = 14, R = 22;
    const lo = 0.1, hi = 100;
    const x = (ms) => L + (W - L - R) * (Math.log10(Math.min(hi, Math.max(lo, ms))) - Math.log10(lo)) / (Math.log10(hi) - Math.log10(lo));
    const med = [...runs.map((r) => r.ms)].sort((a, b) => a - b)[Math.floor(runs.length / 2)];
    let svg = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="planning time of each query, log scale">`;
    svg += `<line class="ax" x1="${L}" x2="${W - R}" y1="34" y2="34"/>`;
    for (const t of [0.1, 1, 10, 100]) {
      svg += `<line class="ax" x1="${x(t)}" x2="${x(t)}" y1="31" y2="37"/><text x="${x(t)}" y="50" text-anchor="middle">${t < 1 ? t : t.toFixed(0)}${t === 100 ? ' ms' : ''}</text>`;
    }
    runs.forEach((r, i) => {
      const y = 12 + (i * 7919 % 17);
      svg += `<circle class="dot${r.rrt ? ' rrt' : ''}" cx="${x(r.ms).toFixed(1)}" cy="${y}" r="2.6"><title>${r.ms.toFixed(2)} ms${r.rrt ? ' (RRT-Connect)' : ' (straight)'}</title></circle>`;
    });
    svg += `<line class="med" x1="${x(med)}" x2="${x(med)}" y1="6" y2="34"><title>median ${med.toFixed(2)} ms</title></line>`;
    svg += '</svg>';
    el.innerHTML = svg + '<div class="key"><span><i style="background:var(--blue)"></i>straight path</span>'
      + '<span><i style="background:var(--orange)"></i>RRT-Connect + shortcuts</span><span>| median</span></div>';
  }
  $('randgoal').onclick = () => {
    if (preset) {
      const n = preset.poses.length;
      poseIdx = (poseIdx + 1 + Math.floor(Math.random() * (n - 1))) % n;
      goal.position.fromArray(preset.poses[poseIdx]);
      ghostQ = null;
      updateGhost();
      return;
    }
    for (let k = 0; k < 40; k++) {
      goal.position.set(0.3 + 0.45 * Math.random(), -0.5 + Math.random(), 0.05 + 0.6 * Math.random());
      $('yaw').value = Math.round(-90 + 180 * Math.random());
      $('yawv').textContent = `${$('yaw').value}°`;
      try {
        const r = call({ cmd: 'ik', pos: goal.position.toArray(), yaw: yaw(), seed: arm.q });
        if (!call({ cmd: 'check', q: r.q, boxes: boxes() }).colliding) break;
      } catch (e) { /* try another */ }
    }
    ghostQ = null;
    updateGhost();
  };
  $('yaw').oninput = (e) => {
    $('yawv').textContent = `${e.target.value}°`;
    updateGhost();
  };
  sceneSel.onchange = () => loadScene(sceneSel.value);
  $('addbox').onclick = () => {
    const m = boxMesh({ min: [0.45, -0.25, 0.0], max: [0.55, -0.15, 0.3] }, obstacleMat, true);
    meshes.push(m);
    group.add(m);
    select(m);
    updateGhost();
  };
  $('delbox').onclick = () => {
    if (!selected || selected === goal) return;
    group.remove(selected);
    meshes = meshes.filter((m) => m !== selected);
    select(null);
    updateGhost();
  };

  modes.plan = {
    enter() {
      group.visible = true;
      transform.showZ = true;
      transform.setMode('translate');
      select(goal);
      ghostQ = null;
      updateGhost();
      stats([['', 'Drag the goal, then plan.']]);
    },
    leave() {
      group.visible = false;
      ghost.visible = false;
      select(null);
    },
    click(ray) {
      if (busy) return;
      const hand = handMesh.visible ? [handMesh] : [];
      const hit = ray.intersectObjects([...meshes.filter((m) => m.userData.editable), ...goal.children, ...hand])[0];
      if (!hit) return select(goal);
      transform.setMode('translate');
      select(goal.children.includes(hit.object) ? goal : hit.object);
    },
  };
  loadScene('table_post');
}

// ---- Pick & place
{
  const group = new THREE.Group();
  scene.add(group);
  group.visible = false;
  const table = boxMesh(TABLE, tableMat, false);
  const post = boxMesh(POST, obstacleMat, false);
  post.visible = false;
  group.add(table, post, tableLegs());
  // objects to choose from: shape, edges or diameter x height (m), colour
  const OBJECTS = [
    { name: 'Cube', shape: 'box', size: [0.05, 0.05, 0.05], color: 0xa371f7 },
    { name: 'Tea box', shape: 'box', size: [0.04, 0.12, 0.07], color: 0x2ea043 },
    { name: 'Can', shape: 'cylinder', size: [0.066, 0.066, 0.1], color: 0xd73a49 },
    { name: 'Bottle', shape: 'cylinder', size: [0.06, 0.06, 0.2], color: 0x58a6ff },
    { name: 'Ball', shape: 'sphere', size: [0.06, 0.06, 0.06], color: 0xf0883e },
    { name: 'Domino', shape: 'box', size: [0.08, 0.03, 0.02], color: 0xe6edf3 },
    { name: 'Big box (wider than the jaws)', shape: 'box', size: [0.1, 0.1, 0.1], color: 0x8b949e },
  ];
  const sel = $('objsel');
  OBJECTS.forEach((o, i) => sel.add(new Option(o.name, i)));
  let kind = OBJECTS[0];
  let size = kind.size.slice();
  let yaw = 0;
  const obj = new THREE.Group();
  const objMat = new THREE.MeshStandardMaterial({ color: kind.color, roughness: 0.45 });
  let objMesh = null;
  function shapeObject() {
    const k = +$('objscale').value / 100;
    size = kind.size.map((x) => x * k);
    if (objMesh) obj.remove(objMesh);
    let g;
    if (kind.shape === 'box') g = new THREE.BoxGeometry(...size);
    else if (kind.shape === 'cylinder') {
      g = new THREE.CylinderGeometry(size[0] / 2, size[0] / 2, size[2], 40);
      g.rotateX(Math.PI / 2);
    } else g = new THREE.SphereGeometry(size[0] / 2, 32, 20);
    objMat.color.set(kind.color);
    objMesh = new THREE.Mesh(g, objMat);
    objMesh.castShadow = objMesh.receiveShadow = true;
    obj.add(objMesh);
    obj.position.z = size[2] / 2;
    obj.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
  }
  obj.position.set(0.55, -0.25, 0);
  shapeObject();
  sel.onchange = () => {
    kind = OBJECTS[+sel.value];
    shapeObject();
  };
  $('objscale').oninput = (e) => {
    $('objscalev').textContent = `${e.target.value}%`;
    shapeObject();
  };
  $('objyaw').oninput = (e) => {
    yaw = (+e.target.value * Math.PI) / 180;
    $('objyawv').textContent = `${e.target.value}°`;
    shapeObject();
  };
  const objectReq = () => ({ shape: kind.shape, center: obj.position.toArray(), size, yaw });
  const objectBox = () => {
    // the box around it, as the planner sees it during the reach
    const b = new THREE.Box3().setFromObject(objMesh);
    return { min: b.min.toArray(), max: b.max.toArray() };
  };
  const place = new THREE.Mesh(new THREE.RingGeometry(0.035, 0.05, 40),
    new THREE.MeshBasicMaterial({ color: 0x58a6ff, side: THREE.DoubleSide }));
  place.position.set(0.5, 0.25, 0.002);
  group.add(obj, place);
  let graspLine = null;
  let seed = 1;

  const boxes = () => ($('post').checked ? [TABLE, POST] : [TABLE]);
  function clampOnTable(m) {
    m.position.x = THREE.MathUtils.clamp(m.position.x, TABLE.min[0] + 0.05, TABLE.max[0] - 0.05);
    m.position.y = THREE.MathUtils.clamp(m.position.y, TABLE.min[1] + 0.05, TABLE.max[1] - 0.05);
  }
  transform.addEventListener('objectChange', () => {
    if (mode !== 'pick') return;
    clampOnTable(obj);
    clampOnTable(place);
    obj.position.z = size[2] / 2;
    place.position.z = 0.002;
  });
  $('post').onchange = (e) => { post.visible = e.target.checked; };

  async function home() {
    setBusy(true);
    try {
      const r = call({ cmd: 'plan', start: arm.q, goal: HOME, boxes: [...boxes(), objectBox()], seed: seed++ });
      await play([{ label: 'home', q: r.q, opening: [OPEN, OPEN], object: null }]);
    } catch (err) {
      log(err.message, 'bad');
    }
    setBusy(false);
  }

  $('pick').onclick = async () => {
    select(null);
    setBusy(true);
    statusEl.textContent = 'planning the grasp and the motions…';
    await nextFrame();
    const t0 = performance.now();
    try {
      const r = call({
        cmd: 'pick_place', q: arm.q, boxes: boxes(), object: objectReq(),
        place: [place.position.x, place.position.y], seed: seed++,
      });
      const ms = performance.now() - t0;
      const g = r.grasp;
      if (graspLine) group.remove(graspLine);
      const c = v3(g.center);
      const h = v3(g.closing).multiplyScalar(g.width / 2 + 0.01);
      graspLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints([c.clone().sub(h), c.clone().add(h)]),
        new THREE.LineBasicMaterial({ color: 0xf0883e }));
      group.add(graspLine);
      stats([
        ['planning time', `${ms.toFixed(1)} ms for the grasp and every motion`],
        ['object', `${kind.name.split(' (')[0]} · ${size.map((x) => (100 * x).toFixed(1)).join(' × ')} cm`],
        ['grasps', `${r.sampled} antipodal · ${r.certified} reachable · ${r.candidates} the hand fits`],
        ['jaws', cm(g.width)],
        ['approach', Math.abs(g.approach[2]) > 0.9 ? 'from above' : 'from the side'],
        ['motions', r.segments.map((s) => s.label.split(' (')[0]).join(' → ')],
      ]);
      log(`pick & place planned in ${ms.toFixed(1)} ms`, 'ok');
      await play(r.segments, obj);
      graspLine.visible = false;
      const e = r.object_end;
      obj.position.set(e[0], e[1], size[2] / 2);
      obj.quaternion.set(e[3], e[4], e[5], e[6]);
      // keep the turn it was set down with
      yaw = new THREE.Euler().setFromQuaternion(obj.quaternion, 'ZYX').z;
      $('objyaw').value = Math.round((yaw * 180) / Math.PI);
      $('objyawv').textContent = `${$('objyaw').value}°`;
      // next time: bring it back
      place.position.set(c.x, c.y, 0.002);
    } catch (err) {
      log(err.message, 'bad');
      statusEl.textContent = err.message;
    }
    setBusy(false);
  };
  $('pickhome').onclick = home;

  modes.pick = {
    enter() {
      group.visible = true;
      transform.setMode('translate');
      transform.showZ = false;
      select(obj);
      stats([['', 'Choose an object, drag it and the blue marker, then pick.']]);
    },
    leave() {
      group.visible = false;
      transform.showZ = true;
      select(null);
    },
    click(ray) {
      if (busy) return;
      const hit = ray.intersectObjects([objMesh, place])[0];
      if (hit) select(hit.object === objMesh ? obj : place);
    },
  };
}

// ---- Active grasp
{
  const group = new THREE.Group();
  scene.add(group);
  group.visible = false;
  const table = boxMesh(TABLE, tableMat, false);
  group.add(table, tableLegs());

  const bar = new THREE.Group();
  const wood = new THREE.Mesh(unitBox, new THREE.MeshStandardMaterial({ color: 0xb8854c, roughness: 0.7 }));
  const steel = new THREE.Mesh(unitBox, new THREE.MeshStandardMaterial({ color: 0x9aa3ad, roughness: 0.3, metalness: 0.6 }));
  wood.castShadow = steel.castShadow = wood.receiveShadow = steel.receiveShadow = true;
  bar.add(wood, steel);
  group.add(bar);

  const dotGeo = new THREE.SphereGeometry(0.003, 6, 4);
  const centreDots = new THREE.InstancedMesh(dotGeo, new THREE.MeshBasicMaterial({ color: 0x58a6ff }), 300);
  const comDots = new THREE.InstancedMesh(dotGeo, new THREE.MeshBasicMaterial({ color: 0xf0883e }), 300);
  group.add(centreDots, comDots);
  const outline = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1)),
    new THREE.LineBasicMaterial({ color: 0x58a6ff }));
  group.add(outline);
  const contacts = new THREE.Group();
  group.add(contacts);
  const hitMat = new THREE.MeshStandardMaterial({ color: 0xf85149, emissive: 0x5c1010 });
  const missMat = new THREE.MeshStandardMaterial({ color: 0x8b949e });

  let state = null;
  let seed = 1 + Math.floor(Math.random() * 1000);

  function shapeBar(s) {
    const [w, l, h] = s.object.size;
    const head = 0.06;
    const side = Math.sign(s.truth[3]) || 1;
    wood.scale.set(w, l - head, h);
    wood.position.set(0, -side * head / 2, 0);
    steel.scale.set(w + 0.003, head, h + 0.003);
    steel.position.set(0, side * (l / 2 - head / 2), 0);
  }
  function placeBar(s) {
    const [x, y, yaw] = s.truth;
    bar.position.set(x, y, s.object.base_z + s.object.size[2] / 2);
    bar.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
  }
  function showBelief(s) {
    const top = s.object.base_z + s.object.size[2] + 0.004;
    const m = new THREE.Matrix4();
    s.particles.forEach((p, i) => {
      m.makeTranslation(p[0], p[1], top);
      centreDots.setMatrixAt(i, m);
      // centre of mass: along the bar (its local y) from the centre
      m.makeTranslation(p[0] - Math.sin(p[2]) * p[3], p[1] + Math.cos(p[2]) * p[3], top + 0.002);
      comDots.setMatrixAt(i, m);
    });
    centreDots.count = comDots.count = s.particles.length;
    centreDots.instanceMatrix.needsUpdate = comDots.instanceMatrix.needsUpdate = true;
    const [x, y, yaw] = s.mean;
    const [w, l, h] = s.object.size;
    outline.scale.set(w, l, h);
    outline.position.set(x, y, s.object.base_z + h / 2);
    outline.rotation.set(0, 0, yaw);
    stats([
      ['P(lift) of the best grasp', pct(s.best.p)],
      ['position uncertainty', `±${cm(s.spread_m)}`],
      ['weight uncertainty', `±${cm(s.std[3])} along the bar`],
      ['probes', `${s.probes}`],
      ['failed grasps', `${s.failed}`],
    ]);
  }
  function addContact(c) {
    const m = new THREE.Mesh(new THREE.SphereGeometry(c[3] ? 0.008 : 0.006, 16, 10), c[3] ? hitMat : missMat);
    m.position.set(c[0], c[1], c[2] + 0.004);
    contacts.add(m);
  }

  function reset() {
    state = call({ cmd: 'active_reset', seed: seed++ });
    contacts.clear();
    shapeBar(state);
    placeBar(state);
    showBelief(state);
    arm.set(HOME, OPEN);
    log(`new bar (seed ${seed - 1}): its pose and heavy end are hidden from the robot`, 'info');
  }

  function describe(a) {
    if (a.Touch) return 'touch';
    if (a.Heft) return 'heft (lift 2 cm, read the wrist torque, set down)';
    return 'grasp';
  }

  async function act(action, why) {
    setBusy(true);
    try {
      if (why) log(why, 'info');
      const r = call({ cmd: 'active_do', action, q: arm.q });
      await play(r.segments, bar);
      for (const c of r.contacts) addContact(c);
      const rd = r.reading;
      if (rd.Touched !== undefined) log(rd.Touched ? 'touch: contact — the bar is here' : 'touch: nothing — the bar is not here', rd.Touched ? 'bad' : '');
      else if (rd.Grasped) {
        const o = rd.Grasped;
        if (o.Holds) log(`${action.Heft ? 'heft' : 'grasp'}: holds · wrist torque ${o.Holds.torque_nm.toFixed(2)} N·m`, 'ok');
        else if (o.Slips) log(`${action.Heft ? 'heft' : 'grasp'}: slips · wrist torque ${o.Slips.torque_nm.toFixed(2)} N·m — the weight is off to one side`, action.Heft ? 'info' : 'bad');
        else if (o.LandsOnTop !== undefined) log('a finger landed on top of the bar', 'bad');
        else log('the jaws closed on air', 'bad');
      }
      state = r.state;
      showBelief(state);
      if (state.lifted) {
        log(`lifted · ${state.probes} probes, ${state.failed} failed grasps`, 'ok');
        statusEl.textContent = `lifted · ${state.probes} probes, ${state.failed} failed grasps`;
      }
    } catch (err) {
      log(err.message, 'bad');
    }
    setBusy(false);
  }

  async function next() {
    if (state.lifted) return log('already lifted — try a new bar', 'info');
    statusEl.textContent = 'choosing the most informative action…';
    setBusy(true);
    await nextFrame();
    const c = call({ cmd: 'active_choose' });
    setBusy(false);
    const what = describe(c.action);
    const why = c.action.Grasp
      ? (c.p_now >= 0.9
        ? `P(lift) ${pct(c.p_now)}: sure enough → grasp`
        : `P(lift) ${pct(c.p_now)}: no probe is expected to help much more → grasp`)
      : `P(lift) ${pct(c.p_now)} → a ${what.split(' ')[0]} here is expected to make it ${pct(c.p_after)}`;
    await act(c.action, why);
  }

  $('anext').onclick = next;
  $('arun').onclick = async () => {
    for (let k = 0; k < 14 && !state.lifted; k++) await next();
  };
  $('agrasp').onclick = () => {
    if (state.lifted) return log('already lifted — try a new bar', 'info');
    act({ Grasp: state.best.grasp }, `reactive: grasp where success is likeliest now (P ${pct(state.best.p)})`);
  };
  $('areset').onclick = reset;
  $('truth').onchange = (e) => { bar.visible = e.target.checked; };

  modes.active = {
    enter() {
      group.visible = true;
      select(null);
      reset();
    },
    leave() {
      group.visible = false;
    },
    click(ray) {
      if (busy || state.lifted) return;
      const hit = ray.intersectObject(table)[0];
      if (!hit || hit.point.z < -0.001) return;
      act({ Touch: { x_m: hit.point.x, y_m: hit.point.y } }, 'your touch');
    },
  };
}

// ---- Cloth
{
  const group = new THREE.Group();
  scene.add(group);
  group.visible = false;
  // a shorter table, with the second arm's pedestal past its far end
  const CLOTH_TABLE = { min: [TABLE.min[0], -0.55, TABLE.min[2]], max: [INIT.arm2_base[0] - 0.16, 0.55, TABLE.max[2]] };
  const table = boxMesh(CLOTH_TABLE, tableMat, false);
  const pedestal2 = pedestal.clone();
  pedestal2.position.set(INIT.arm2_base[0], INIT.arm2_base[1], FLOOR_Z / 2);
  group.add(table, tableLegs(CLOTH_TABLE), pedestal2);

  // a canvas texture per material
  function clothMap(paint) {
    return surfaceMap(256, (g) => {
      paint(g);
      const img = g.getImageData(0, 0, 256, 256);
      for (let i = 0; i < img.data.length; i += 4) {
        const x = (i / 4) % 256, y = i >> 10;
        // Alternate which thread passes over at each crossing.
        const thread = ((x ^ y) & 4) ? x : y;
        const n = (Math.random() - 0.5) * 24 + ((thread & 3) === 0 ? -18 : 6);
        img.data[i] += n;
        img.data[i + 1] += n;
        img.data[i + 2] += n;
      }
      g.putImageData(img, 0, 0);
    });
  }
  const fill = (g, color, x, y, w, h) => { g.fillStyle = color; g.fillRect(x, y, w, h); };
  const LOOKS = {
    towel: { roughness: 0.95, paint: (g) => {
      fill(g, '#e8edf1', 0, 0, 256, 256);
      fill(g, '#3f74ad', 0, 20, 256, 16); fill(g, '#3f74ad', 0, 220, 256, 16);
      fill(g, '#93b8de', 0, 42, 256, 4); fill(g, '#93b8de', 0, 210, 256, 4);
    } },
    napkin: { roughness: 0.85, paint: (g) => {
      fill(g, '#f4efe6', 0, 0, 256, 256);
      g.globalAlpha = 0.45;
      for (let k = 0; k < 256; k += 32) { fill(g, '#c0392b', k, 0, 16, 256); fill(g, '#c0392b', 0, k, 256, 16); }
      g.globalAlpha = 1;
    } },
    scarf: { roughness: 0.7, paint: (g) => {
      fill(g, '#6b3fa0', 0, 0, 256, 256);
      for (let k = 0; k < 256; k += 24) fill(g, '#9b6fd0', 0, k, 256, 6);
      fill(g, '#e0c060', 0, 0, 256, 8); fill(g, '#e0c060', 0, 248, 256, 8);
    } },
    felt: { roughness: 1.0, paint: (g) => fill(g, '#5d7a5a', 0, 0, 256, 256) },
    ribbon: { roughness: 0.35, paint: (g) => {
      fill(g, '#d1243f', 0, 0, 256, 256);
      fill(g, '#f07a8c', 0, 0, 20, 256); fill(g, '#f07a8c', 236, 0, 20, 256);
    } },
  };
  const mats = {};
  const matOf = (name) => {
    if (!mats[name]) {
      const look = LOOKS[name] ?? LOOKS.towel;
      const map = clothMap(look.paint);
      mats[name] = new THREE.MeshStandardMaterial({
        map, bumpMap: map, bumpScale: 0.00035, roughness: look.roughness, side: THREE.DoubleSide,
      });
    }
    return mats[name];
  };
  const matSel = $('cmat');
  for (const m of call({ cmd: 'cloth_materials' })) matSel.add(new Option(m.blurb, m.name));
  let towel = null;
  let nParticles = 0;

  const pickDot = new THREE.Mesh(new THREE.SphereGeometry(0.008, 16, 10), new THREE.MeshBasicMaterial({ color: 0xf0883e }));
  const placeRing = new THREE.Mesh(new THREE.RingGeometry(0.012, 0.02, 32),
    new THREE.MeshBasicMaterial({ color: 0x58a6ff, side: THREE.DoubleSide }));
  pickDot.visible = placeRing.visible = false;
  group.add(pickDot, placeRing);
  let pickAt = null;
  let pinchedOnce = false;

  // a two-armed move playing: the towel follows its script, from its
  // second segment (the first turns the hands)
  let scripted = false;
  /** Steps the towel `dt` seconds with the fingertips where the arm has them. */
  function pull(dt) {
    if (scripted) {
      // in step with the arms: each of their samples names the script
      // frame it ends with
      const f = playing && playing.segments[playing.seg].f;
      if (f) {
        const j = Math.min(Math.floor(playing.t), f.length - 1);
        if (wasm.cloth_script_to(f[j]) <= 0) scripted = false;
        show();
      }
      return;
    }
    const t = new THREE.Vector3().setFromMatrixPosition(arm.tool);
    // the jaws close along the tool's x axis
    const c = new THREE.Vector3().setFromMatrixColumn(arm.tool, 0);
    const p = wasm.cloth_step(t.x, t.y, t.z, c.x, c.y, c.z, arm.opening < 0.012 ? 1 : 0, dt);
    if (p >= 0) pinchedOnce = true;
    show();
  }
  function show() {
    const src = new Float32Array(wasm.memory.buffer, wasm.cloth_ptr(), wasm.cloth_len());
    const pos = towel.geometry.attributes.position;
    pos.array.set(src);
    pos.needsUpdate = true;
    towel.geometry.computeVertexNormals();
    towel.geometry.computeBoundingSphere();
  }

  function newTowel() {
    const info = call({ cmd: 'cloth_reset', material: matSel.value });
    if (towel) {
      group.remove(towel);
      towel.geometry.dispose();
    }
    const n = info.nx * info.ny;
    nParticles = n;
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * n), 3));
    const uv = new Float32Array(2 * n);
    for (let j = 0; j < info.ny; j++)
      for (let i = 0; i < info.nx; i++) {
        const k = j * info.nx + i;
        uv[2 * k] = i / (info.nx - 1);
        uv[2 * k + 1] = j / (info.ny - 1);
      }
    geo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    geo.setIndex(info.triangles);
    towel = new THREE.Mesh(geo, matOf(info.material));
    towel.castShadow = towel.receiveShadow = true;
    group.add(towel);
    pull(0);
    pickAt = null;
    pickDot.visible = placeRing.visible = false;
    stats([
      [info.material, `${(info.spacing * (info.nx - 1) * 100).toFixed(0)} × ${(info.spacing * (info.ny - 1) * 100).toFixed(0)} cm, ${info.nx} × ${info.ny} particles`],
      ['', `${info.blurb}. Fold it with a button, or click it where to pinch.`],
    ]);
  }

  /** Waits (at most 3 s) for the towel to come to rest. */
  async function settle() {
    const t0 = performance.now();
    while (performance.now() - t0 < 3000) {
      await nextFrame();
      if (call({ cmd: 'cloth_state' }).settled) break;
    }
  }

  async function run(req) {
    setBusy(true);
    statusEl.textContent = 'planning…';
    await nextFrame();
    try {
      const t0 = performance.now();
      const r = call({ cmd: 'cloth_plan', q: arm.q, ...req });
      const ms = performance.now() - t0;
      pickDot.position.set(...r.pick);
      pickDot.visible = true;
      if (r.place) {
        placeRing.position.set(r.place[0], r.place[1], r.place[2] + 0.002);
        placeRing.visible = true;
      }
      log(`${r.label}: planned in ${ms.toFixed(1)} ms`, 'ok');
      const before = call({ cmd: 'cloth_state' }).coverage;
      pinchedOnce = false;
      await play(r.segments);
      pickDot.visible = placeRing.visible = false;
      if (!pinchedOnce) log('the fingertips closed on nothing: no particle within 2.5 cm', 'bad');
      statusEl.textContent = 'settling…';
      await settle();
      statusEl.textContent = '';
      const s = call({ cmd: 'cloth_state' });
      stats([
        ['action', r.label],
        ['planning time', `${ms.toFixed(1)} ms (pinch, arc and IK at every sample)`],
        ['covers', `${pct(before)} → ${pct(s.coverage)} of its flat area`],
        ['stretch', `${(100 * (s.max_stretch - 1)).toFixed(1)}% at most`],
        ['simulation', `XPBD, ${nParticles} particles, 15 substeps × 3 passes per 1/60 s`],
      ]);
    } catch (err) {
      log(err.message, 'bad');
      statusEl.textContent = err.message;
      pickDot.visible = placeRing.visible = false;
    }
    setBusy(false);
  }

  // spreading: try every candidate in simulation, one per frame, then do the best
  const arrows = new THREE.Group();
  group.add(arrows);
  function clearArrows() {
    arrows.children.forEach((a) => a.dispose?.());
    arrows.clear();
  }
  function arrow(m, color) {
    const from = v3(m.pick);
    const to = v3(m.place);
    from.z = to.z = 0.03;
    const d = to.clone().sub(from);
    const a = new THREE.ArrowHelper(d.clone().normalize(), from, d.length(), color, 0.02, 0.012);
    arrows.add(a);
    return a;
  }
  /** One spreading move; false when no move is predicted to help. */
  async function spreadOnce() {
    const offer = call({ cmd: 'cloth_spread' });
    clearArrows();
    if (!offer.moves.length) return false;
    const shown = offer.moves.map((m) => arrow(m, 0x30363d));
    const tried = [];
    const t0 = performance.now();
    for (let i = 0; i < offer.moves.length; i++) {
      statusEl.textContent = `looking ahead: simulating move ${i + 1} of ${offer.moves.length}…`;
      await nextFrame();
      const c = call({ cmd: 'cloth_rollout', index: i }).coverage;
      tried.push(c);
      // brighter for more table covered than now
      const g = THREE.MathUtils.clamp((c - offer.coverage) / 0.25, 0, 1);
      shown[i].setColor(new THREE.Color().setHSL(0.58, 0.8, 0.25 + 0.45 * g));
    }
    const ms = performance.now() - t0;
    const best = tried.indexOf(Math.max(...tried));
    if (tried[best] < offer.coverage + 0.01) {
      log(`no move is predicted to help (best ${pct(tried[best])} vs ${pct(offer.coverage)} now)`, '');
      clearArrows();
      return false;
    }
    shown.forEach((a, i) => { a.visible = i === best; });
    shown[best].setColor(0x3fb950);
    const plan = call({ cmd: 'cloth_plan', kind: 'spread', index: best, q: arm.q });
    log(`spread: ${offer.moves.length} moves simulated in ${(ms / 1000).toFixed(1)} s; best predicted ${pct(tried[best])}`, 'ok');
    pinchedOnce = false;
    await play(plan.segments);
    clearArrows();
    statusEl.textContent = 'settling…';
    await settle();
    statusEl.textContent = '';
    const s = call({ cmd: 'cloth_state' });
    stats([
      ['action', 'spread it out'],
      ['look-ahead', `${offer.moves.length} pulls simulated in ${(ms / 1000).toFixed(1)} s`],
      ['predicted', `${pct(offer.coverage)} → ${pct(tried[best])}`],
      ['got', `${pct(s.coverage)} of its flat area`],
      ['stretch', `${(100 * (s.max_stretch - 1)).toFixed(1)}% at most`],
    ]);
    return true;
  }
  async function spread(times) {
    setBusy(true);
    try {
      for (let k = 0; k < times; k++) {
        if (!(await spreadOnce())) break;
      }
    } catch (err) {
      log(err.message, 'bad');
      statusEl.textContent = err.message;
      clearArrows();
    }
    setBusy(false);
  }
  // spreading again from how the cloth lies, while it lies under 90% flat
  // (once): what a cell that looks again would do
  const RETRY_BELOW = 0.9;
  const RETRIES = 1;
  async function twoArms(again = RETRIES) {
    setBusy(true);
    let retry = false;
    const pass = again < RETRIES ? ' (again, from how it lay)' : '';
    try {
      const t0 = performance.now();
      const wayName = (way) => `arm ${way % 2 + 1} first${way % 4 >= 2 ? ', hands turned' : ''}${way >= 4 ? ', held up between the arms' : ''}`;
      const report = (way, p) => log(p.failed ? `${wayName(way)}: ${p.failed}`
        : `${wayName(way)}: predicted ${pct(p.predicted)}, arms ${cm(p.arm_gap)} apart at the closest`, p.failed || p.arm_gap < 0.01 ? 'bad' : '');
      // either arm first, then both again with the hands turned, until one
      // is flat enough with the arms apart; where none keeps them 1 cm
      // apart and leaves it flatter, the four again with the cloth held up
      // between the arms
      const workers = planners();
      if (workers) {
        // each arm first on its own core (each keeps its take for the
        // turned hands)
        const { cloth } = call({ cmd: 'cloth_two_begin' });
        let usable = false;
        for (const [round, ways] of [[0, [0, 1]], [1, [2, 3]], [2, [4, 5]], [3, [6, 7]]]) {
          if (round === 2 && usable) break;
          statusEl.textContent = [
            'looking ahead: simulating the whole move with either arm first, side by side…',
            'looking ahead: and again with the hands turned…',
            'looking ahead: none will do; again with the cloth held up between the arms…',
            'looking ahead: and with the hands turned…',
          ][round];
          const replies = await Promise.all(ways.map((way, i) => workers[i].ask({
            cmd: 'cloth_two_plan', q: arm.q, q2: arm2.q, way, export: true, ...(round === 0 ? { cloth } : {}),
          })));
          replies.forEach((p, i) => {
            report(ways[i], p);
            if (p.plan) call({ cmd: 'cloth_two_add', plan: p.plan });
            usable ||= !!p.usable;
          });
          if (replies.some((p) => p.enough)) break;
        }
      } else {
        let usable = false;
        for (let way = 0; way < 8; way++) {
          if (way === 4 && usable) break;
          statusEl.textContent = `looking ahead: simulating the whole move, ${wayName(way)}…`;
          await nextFrame();
          await nextFrame();
          const p = call({ cmd: 'cloth_two_plan', q: arm.q, q2: arm2.q, way });
          report(way, p);
          usable ||= !!p.usable;
          if (p.enough) break;
        }
      }
      const q0 = arm.q.slice(), q20 = arm2.q.slice();
      const r = call({ cmd: 'cloth_two', q: q0, q2: q20 });
      const ms = performance.now() - t0;
      log(`two arms: ${r.tried} way${r.tried > 1 ? 's' : ''} simulated in ${(ms / 1000).toFixed(1)} s; arm ${r.first} lifts first; predicted ${pct(r.before)} → ${pct(r.predicted)}`, 'ok');
      // while the arms play it, the workers play the same plan on the cloth
      // as a real cell might have it instead: what it does not know exactly
      let checks = null;
      if (workers) {
        const own = r.way % 2;
        checks = Promise.all([...Array(r.checks).keys()].map((check) =>
          workers[check < 2 ? own : 1 - own].ask({
            cmd: 'cloth_two_check', q: q0, q2: q20, way: r.way, fresh: r.fresh_take, check,
          }).then((c) => {
            log(c.failed ? `if ${c.check}: ${c.failed}` : `if ${c.check}: ${pct(c.settled)}`, c.failed || c.settled < r.predicted - 0.1 ? 'bad' : '');
            return c;
          })));
      }
      scripted = true;
      await play(r.segments);
      // whatever the arms ran ahead of (a slow frame), play out now
      while (scripted && wasm.cloth_script_to(2 ** 30) > 0);
      scripted = false;
      show();
      statusEl.textContent = 'settling…';
      await settle();
      let band = null;
      if (checks) {
        statusEl.textContent = 'checking the plan against what the cell does not know…';
        const cs = await checks;
        const got = cs.map((c) => (c.failed ? 0 : c.settled));
        band = `${pct(Math.min(...got))}–${pct(Math.max(...got))} on ${cs.length} cells it might really be (table friction ×0.5 / ×1.5, the cloth 1 cm off where it was seen in x / y); worst: ${cs[got.indexOf(Math.min(...got))].check}`;
      }
      statusEl.textContent = '';
      const s = call({ cmd: 'cloth_state' });
      stats([
        ['action', `spread with two arms${pass}`],
        ['look-ahead', `${r.tried} way${r.tried > 1 ? 's' : ''} (either arm first, side by side where the browser has two cores, then with the hands turned only while none leaves it 90% flat with the arms apart, then held up between the arms only where none keeps them 1 cm apart) simulated to the end in ${(ms / 1000).toFixed(1)} s`],
        ['predicted', `${pct(r.before)} → ${pct(r.predicted)}`],
        ['got', `${pct(s.coverage)} of its flat area`],
        ...(band ? [['if the cell is off', band]] : []),
        ['arms', `arm ${r.first} lifts first${r.turned ? ', hands turned' : ''}; ${cm(r.arm_gap)} apart at the closest (collision capsules)`],
        ['move', `${r.duration_s.toFixed(1)} s, three catches: highest point, lowest point, the corner beside it`],
      ]);
      // then, where an edge lies folded back over it, turn that back
      statusEl.textContent = 'looking ahead: turning back a fold…';
      await nextFrame();
      let f = null;
      try {
        f = call({ cmd: 'cloth_flip', q: arm.q, q2: arm2.q });
      } catch (err) {
        log(`fold: ${err.message}`, '');
      }
      if (f) {
        log(`fold: an edge lies folded back; predicted ${pct(f.before)} → ${pct(f.predicted)} turned back`, 'ok');
        scripted = true;
        await play(f.segments);
        while (scripted && wasm.cloth_script_to(2 ** 30) > 0);
        scripted = false;
        show();
        statusEl.textContent = 'settling…';
        await settle();
        const s2 = call({ cmd: 'cloth_state' });
        stats([
          ['action', `spread with two arms, then turn the fold back${pass}`],
          ['predicted', `${pct(r.before)} → ${pct(r.predicted)}; the fold turned back ${pct(f.before)} → ${pct(f.predicted)}`],
          ['got', `${pct(s2.coverage)} of its flat area`],
          ...(band ? [['if the cell is off', `${band} (before the fold was turned back)`]] : []),
          ['fold', `each hand slides a finger under the edge lying folded back and carries it over the fold, ${f.duration_s.toFixed(1)} s; ${cm(f.arm_gap)} apart at the closest`],
        ]);
      }
      statusEl.textContent = '';
      const now = call({ cmd: 'cloth_state' }).coverage;
      if (again > 0 && now < RETRY_BELOW) {
        log(`still ${pct(now)} flat: spreading again from how it lies now`, '');
        retry = true;
      }
    } catch (err) {
      scripted = false;
      // spreading again refused (no flatter) leaves it as it lies
      log(pass ? `again: ${err.message}` : err.message, pass ? '' : 'bad');
      statusEl.textContent = pass ? '' : err.message;
    }
    setBusy(false);
    if (retry) await twoArms(again - 1);
  }
  $('ctwo').onclick = () => twoArms();
  $('cspread').onclick = () => spread(1);
  $('cflat').onclick = () => spread(6);

  $('cdiag').onclick = () => run({ kind: 'diagonal' });
  $('chalf').onclick = () => run({ kind: 'half' });
  $('ccorner').onclick = () => run({ kind: 'corner' });
  $('ccrumple').onclick = () => run({ kind: 'crumple' });
  matSel.onchange = () => {
    if (!busy) newTowel();
  };
  $('creset').onclick = () => {
    if (!busy) newTowel();
  };

  modes.cloth = {
    enter() {
      group.visible = true;
      arm2.visible = true;
      select(null);
      if (!towel) newTowel();
    },
    leave() {
      group.visible = false;
      arm2.visible = false;
      pickAt = null;
      pickDot.visible = placeRing.visible = false;
    },
    click(ray) {
      if (busy) return;
      if (!pickAt) {
        const hit = ray.intersectObject(towel)[0];
        if (!hit) return;
        pickAt = hit.point;
        pickDot.position.copy(hit.point);
        pickDot.visible = true;
        statusEl.textContent = 'now click where to lay it';
        return;
      }
      const hit = ray.intersectObjects([towel, table])[0];
      if (!hit) return;
      const from = pickAt;
      pickAt = null;
      run({ kind: 'custom', pick: [from.x, from.y], place: [hit.point.x, hit.point.y] });
    },
    tick(dt) {
      if (towel) pull(dt * speed);
    },
  };
}

// ------------------------------------------------------------------ tabs, loop

const VIEWS = {
  plan: { pos: [1.75, -1.45, 1.15], target: [0.4, 0, 0.25] },
  pick: { pos: [1.5, -1.2, 0.95], target: [0.5, 0, 0.12] },
  active: { pos: [1.3, 0.62, 0.72], target: [0.48, 0, 0.04] },
  cloth: { pos: [1.55, -1.25, 1.15], target: [0.52, 0, 0.18] },
};
function setView(m) {
  camera.position.set(...VIEWS[m].pos);
  orbit.target.set(...VIEWS[m].target);
  orbit.update();
}

document.querySelectorAll('#tabs button').forEach((b) => {
  b.onclick = () => {
    if (busy || b.dataset.mode === mode) return;
    modes[mode].leave();
    mode = b.dataset.mode;
    document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('active', x === b));
    document.querySelectorAll('#panel section').forEach((s) => { s.hidden = s.dataset.for !== mode; });
    arm.set(HOME, OPEN);
    statusEl.textContent = '';
    setView(mode);
    modes[mode].enter();
  };
});

function resize() {
  const w = view.clientWidth;
  const h = view.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();

const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const dt = Math.min(clock.getDelta(), 0.1);
  stepPlayback(dt);
  modes[mode].tick?.(dt);
  orbit.update();
  renderer.render(scene, camera);
});

modes.plan.enter();
$('loading').remove();
window.__call = call;
window.__ready = true;
