// The robot cell both pages stand their robots in: a lab floor, the cell's
// mat and safety tape, a fence of clear panels with its signs and stack
// light, panelled walls with a band of light and high windows, parts racks,
// an electrical cabinet, a workbench, a pallet of boxes, a door and a fire
// extinguisher beyond the fence, and the robots' cables on the floor. Sizes
// are in metres.
import * as THREE from 'three';
import { EffectComposer } from './vendor/three/EffectComposer.js';
import { RenderPass } from './vendor/three/RenderPass.js';
import { GTAOPass } from './vendor/three/GTAOPass.js';
import { OutputPass } from './vendor/three/OutputPass.js';

export function surfaceMap(size, paint) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  paint(c.getContext('2d'));
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

// `cell`: the mat's extent {x0, x1, y0, y1} at height `floorZ`; `room`: the
// walls' width and depth, centred on the origin; `racks`: [x, y, rotation]
// for each rack, against the walls; `props`: [x, y, rotation] of the
// cabinet, bench, pallet, door and extinguisher, each facing its local +x
// (rotation 0 against the -x wall); `bases`: [x, y] of the robots, whose
// cables, `cable` m in radius, run to the cabinet. Returns the group, added
// to `parent`.
export function robotCell(parent, { floorZ, cell, room, racks, props = {}, bases = [], cable = 0.012 }) {
  const cellGroup = new THREE.Group();
  const CELL = cell, W = room.w, Dp = room.d;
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
  epoxy.repeat.set(2.5 * W, 2.5 * W);
  // ---- the cell: a lab floor, a fenced work cell, walls with panels and lights
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(4 * W, 4 * W),
    new THREE.MeshPhysicalMaterial({ color: 0x6f7880, map: epoxy, roughness: 0.5, clearcoat: 0.35, clearcoatRoughness: 0.3 }));
  floor.position.z = floorZ;
  floor.receiveShadow = true;
  cellGroup.add(floor);

  // the cell's floor mat and the yellow-and-black tape round it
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
  mat.position.set(cellMid[0], cellMid[1], floorZ + 0.002);
  mat.receiveShadow = true;
  cellGroup.add(mat);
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
    tape.position.set(x, y, floorZ + 0.004);
    tape.rotation.z = rot;
    tape.receiveShadow = true;
    cellGroup.add(tape);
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
      post.position.set(p[0], p[1], floorZ + FENCE_H / 2);
      post.castShadow = true;
      cellGroup.add(post);
    }
    for (const z of [0.08, FENCE_H - 0.02, 1.05]) {
      const rail = new THREE.Mesh(new THREE.BoxGeometry(len, 0.022, 0.022), postMat);
      rail.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, floorZ + z);
      rail.rotation.z = ang;
      cellGroup.add(rail);
    }
    const panel = new THREE.Mesh(new THREE.PlaneGeometry(len, FENCE_H - 0.12), panelMat);
    panel.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, floorZ + FENCE_H / 2 + 0.03);
    panel.rotation.set(Math.PI / 2, ang, 0, 'ZXY');
    panel.rotation.order = 'ZXY';
    panel.rotation.z = ang;
    cellGroup.add(panel);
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
  wallTex.repeat.set(W, 1);
  const walls = new THREE.Mesh(new THREE.BoxGeometry(W, Dp, 5),
    new THREE.MeshStandardMaterial({ color: 0xffffff, map: wallTex, roughness: 0.85, side: THREE.BackSide }));
  walls.position.z = floorZ + 2.49;
  cellGroup.add(walls);
  // Bands round the walls (skirting, a darker dado, a strip of light):
  // four inward-facing planes each, open above and below, so that no
  // camera height ever looks at the inside of a lid.
  function sleeve(inset, z0, z1, mat) {
    const h = z1 - z0;
    for (const [w, x, y, rot] of [
      [W - 2 * inset, 0, -Dp / 2 + inset, 0], [W - 2 * inset, 0, Dp / 2 - inset, Math.PI],
      [Dp - 2 * inset, -W / 2 + inset, 0, -Math.PI / 2], [Dp - 2 * inset, W / 2 - inset, 0, Math.PI / 2]]) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), mat);
      m.rotation.set(Math.PI / 2, 0, rot, 'ZXY');
      m.position.set(x, y, floorZ + (z0 + z1) / 2);
      m.receiveShadow = true;
      cellGroup.add(m);
    }
  }
  sleeve(0.01, 0.0, 0.14, new THREE.MeshStandardMaterial({ color: 0x3b434b }));
  sleeve(0.015, 0.14, 1.0, new THREE.MeshStandardMaterial({ color: 0x8a96a1, roughness: 0.7 }));
  sleeve(0.02, 2.325, 2.375, new THREE.MeshBasicMaterial({ color: 0xf4f8ff }));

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
    g.position.set(x, y, floorZ);
    g.rotation.z = rot;
    cellGroup.add(g);
  }
  for (const [x, y, rot] of racks) rack(x, y, rot);

  // ---- props beyond the fence
  const std = (color, roughness = 0.6, metalness = 0) => new THREE.MeshStandardMaterial({ color, roughness, metalness });
  const box = (g, w, d, h, mat, x, y, z) => {
    // w along local x, d along local y, h up; (x, y, z) its centre
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), mat);
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    g.add(m);
    return m;
  };
  const cyl = (g, r, h, mat, x, y, z, seg = 20) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, seg), mat);
    m.rotation.x = Math.PI / 2;
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    g.add(m);
    return m;
  };
  const place = (g, at) => {
    g.position.set(at[0], at[1], floorZ);
    g.rotation.z = at[2] ?? 0;
    cellGroup.add(g);
  };
  const label = (w, h, paint, size = 256) => {
    const t = surfaceMap(size, paint);
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshStandardMaterial({ map: t, roughness: 0.5 }));
    return m;
  };
  // a plane facing local +x
  const faceX = (m, x, y, z) => {
    m.rotation.set(Math.PI / 2, 0, Math.PI / 2, 'ZXY');
    m.position.set(x, y, z);
    return m;
  };
  const darkMat = std(0x24282e, 0.45, 0.4);
  const steelMat = std(0x9ea7b0, 0.35, 0.7);

  // an electrical cabinet: RAL 7035 grey, two doors, a screen and an
  // emergency stop
  if (props.cabinet) {
    const g = new THREE.Group();
    const grey = new THREE.MeshPhysicalMaterial({ color: 0xd6d7d1, roughness: 0.42, metalness: 0.25, clearcoat: 0.3 });
    box(g, 0.1, 1.2, 0.1, darkMat, 0, 0, 0.05);
    box(g, 0.45, 1.2, 1.9, grey, 0, 0, 1.05);
    box(g, 0.004, 0.006, 1.8, darkMat, 0.226, 0, 1.05); // the seam between the doors
    for (const y of [-0.06, 0.06]) box(g, 0.03, 0.02, 0.16, darkMat, 0.24, y, 1.15);
    const screen = label(0.26, 0.17, (c) => {
      c.fillStyle = '#0d1117'; c.fillRect(0, 0, 256, 256);
      c.fillStyle = '#2ea043'; c.fillRect(16, 20, 224, 28);
      c.fillStyle = '#c9d1d9'; c.font = 'bold 22px sans-serif'; c.fillText('RUNNING', 70, 43);
      c.strokeStyle = '#58a6ff'; c.lineWidth = 3; c.beginPath();
      for (let x = 0; x < 224; x += 4) c.lineTo(16 + x, 150 + 40 * Math.sin(x / 18) * Math.exp(-x / 300));
      c.stroke();
      c.fillStyle = '#8b949e'; c.font = '18px sans-serif';
      ['J1  0.00', 'J2 -0.79', 'J4 -2.36'].forEach((t, i) => c.fillText(t, 20, 205 + 18 * i));
    });
    screen.material.emissive = new THREE.Color(0xffffff);
    screen.material.emissiveMap = screen.material.map;
    screen.material.emissiveIntensity = 0.7;
    g.add(faceX(screen, 0.227, -0.3, 1.45));
    box(g, 0.02, 0.09, 0.09, std(0xf2c230, 0.5), 0.235, -0.3, 1.22);
    cyl(g, 0.028, 0.03, std(0xd1242f, 0.35), 0.255, -0.3, 1.22).rotation.set(0, 0, Math.PI / 2);
    const plate = label(0.2, 0.07, (c) => {
      c.fillStyle = '#f0f0f0'; c.fillRect(0, 0, 256, 256);
      c.fillStyle = '#1b1d20'; c.font = 'bold 60px sans-serif'; c.fillText('=A1  CELL 01', 8, 150);
    });
    g.add(faceX(plate, 0.227, 0.3, 1.75));
    // a warning sticker
    const volt = label(0.1, 0.1, (c) => {
      c.fillStyle = '#f2c230'; c.beginPath(); c.moveTo(128, 10); c.lineTo(250, 240); c.lineTo(6, 240); c.fill();
      c.fillStyle = '#1b1d20'; c.font = 'bold 150px sans-serif'; c.fillText('⚡', 60, 220);
    });
    volt.material.transparent = true;
    g.add(faceX(volt, 0.227, 0.3, 1.45));
    place(g, props.cabinet);
  }

  // a workbench with a monitor, keyboard and toolbox
  if (props.bench) {
    const g = new THREE.Group();
    const top = new THREE.MeshStandardMaterial({
      roughness: 0.55,
      map: surfaceMap(512, (c) => {
        c.fillStyle = '#b98b5a'; c.fillRect(0, 0, 512, 512);
        for (let i = 0; i < 512; i += 32) {
          c.fillStyle = `rgba(${90 + (i * 7) % 40},${55 + (i * 3) % 20},30,0.18)`;
          c.fillRect(0, i, 512, 30);
        }
        c.strokeStyle = 'rgba(70,40,20,0.12)';
        for (let i = 0; i < 300; i++) {
          const y = (i * 97) % 512;
          c.beginPath(); c.moveTo(0, y); c.bezierCurveTo(170, y + 6, 340, y - 6, 512, y + 2); c.stroke();
        }
      }),
    });
    box(g, 0.75, 1.6, 0.04, top, 0, 0, 0.9);
    for (const x of [-0.33, 0.33]) for (const y of [-0.75, 0.75]) box(g, 0.04, 0.04, 0.88, steelMat, x, y, 0.44);
    box(g, 0.7, 1.55, 0.02, std(0x5d6873, 0.5, 0.4), 0, 0, 0.18);
    // monitor
    box(g, 0.18, 0.22, 0.015, darkMat, -0.2, 0.25, 0.93);
    box(g, 0.03, 0.04, 0.3, darkMat, -0.22, 0.25, 1.07);
    box(g, 0.03, 0.62, 0.38, darkMat, -0.2, 0.25, 1.27);
    const ui = label(0.58, 0.34, (c) => {
      c.fillStyle = '#161b22'; c.fillRect(0, 0, 512, 512);
      c.fillStyle = '#0d1117'; c.fillRect(0, 0, 150, 512);
      c.fillStyle = '#30363d'; for (let i = 0; i < 9; i++) c.fillRect(14, 30 + 50 * i, 120, 26);
      c.strokeStyle = '#3fb950'; c.lineWidth = 6; c.beginPath();
      for (let x = 0; x < 330; x += 6) c.lineTo(170 + x, 300 - 140 * Math.sin(x / 70) ** 2);
      c.stroke();
      c.strokeStyle = '#58a6ff'; c.beginPath();
      for (let x = 0; x < 330; x += 6) c.lineTo(170 + x, 420 - 60 * Math.cos(x / 40));
      c.stroke();
    }, 512);
    ui.material.emissive = new THREE.Color(0xffffff);
    ui.material.emissiveMap = ui.material.map;
    ui.material.emissiveIntensity = 0.8;
    g.add(faceX(ui, -0.184, 0.25, 1.27));
    box(g, 0.15, 0.44, 0.015, std(0x30363d, 0.6), 0.05, 0.25, 0.928);
    box(g, 0.1, 0.06, 0.02, std(0x30363d, 0.6), 0.06, 0.6, 0.93);
    // a red toolbox on the shelf, a parts tray on the top
    const red = std(0xc0392b, 0.4, 0.3);
    box(g, 0.3, 0.55, 0.22, red, 0, -0.35, 0.3);
    box(g, 0.02, 0.3, 0.02, darkMat, 0, -0.35, 0.43);
    box(g, 0.3, 0.4, 0.07, std(0x4b6b8c, 0.55), 0.05, -0.45, 0.955);
    place(g, props.bench);
  }

  // a Euro pallet with a stack of cardboard boxes
  if (props.pallet) {
    const g = new THREE.Group();
    const wood = std(0xc8a675, 0.85);
    for (const y of [-0.55, 0, 0.55]) box(g, 0.8, 0.1, 0.022, wood, 0, y, 0.133);
    for (let i = 0; i < 5; i++) box(g, 0.1, 1.2, 0.022, wood, -0.35 + 0.175 * i, 0, 0.155);
    for (const x of [-0.35, 0, 0.35]) for (const y of [-0.55, 0, 0.55]) box(g, 0.1, 0.12, 0.078, wood, x, y, 0.061);
    for (const y of [-0.55, 0, 0.55]) box(g, 0.8, 0.1, 0.022, wood, 0, y, 0.011);
    const kraft = new THREE.MeshStandardMaterial({
      roughness: 0.9,
      map: surfaceMap(256, (c) => {
        c.fillStyle = '#b8936a'; c.fillRect(0, 0, 256, 256);
        c.fillStyle = 'rgba(80,60,40,0.08)'; for (let i = 0; i < 256; i += 3) c.fillRect(0, i, 256, 1);
        c.fillStyle = '#c9a77d'; c.fillRect(112, 0, 32, 256);
        c.fillStyle = '#f2f2f2'; c.fillRect(30, 150, 70, 50);
        c.fillStyle = '#333'; for (let i = 0; i < 5; i++) c.fillRect(36, 158 + 8 * i, 58 - 7 * i, 3);
      }),
    });
    const sizes = [[0.4, 0.6, 0.35], [0.4, 0.6, 0.35], [0.4, 0.6, 0.3], [0.4, 0.6, 0.3], [0.38, 0.5, 0.3]];
    const spots = [[-0.2, -0.3, 0], [-0.2, 0.3, 0], [0.2, -0.3, 0], [0.2, 0.3, 0], [0.0, 0.05, 1]];
    sizes.forEach((sz, i) => {
      const [x, y, layer] = spots[i];
      const z0 = 0.166 + layer * 0.35;
      const b = box(g, sz[0], sz[1], sz[2], kraft, x, y, z0 + sz[2] / 2);
      b.rotation.z = layer ? 0.12 : (i % 2 ? 0.02 : -0.015);
    });
    place(g, props.pallet);
  }

  // a door in the wall, an exit sign over it
  if (props.door) {
    const g = new THREE.Group();
    box(g, 0.06, 1.1, 2.2, std(0x3b434b, 0.5, 0.4), 0.0, 0, 1.1);
    box(g, 0.05, 0.96, 2.1, std(0x8d98a3, 0.45, 0.3), 0.02, 0, 1.05);
    box(g, 0.06, 0.14, 0.03, steelMat, 0.06, -0.36, 1.0);
    const glass = new THREE.MeshPhysicalMaterial({ color: 0xbfd4e6, roughness: 0.1, metalness: 0, transparent: true, opacity: 0.55 });
    box(g, 0.052, 0.3, 0.6, glass, 0.03, 0, 1.55);
    const exit = label(0.36, 0.14, (c) => {
      c.fillStyle = '#1a7f37'; c.fillRect(0, 0, 256, 256);
      c.fillStyle = '#ffffff'; c.font = 'bold 120px sans-serif'; c.fillText('EXIT', 18, 175);
    });
    exit.material.emissive = new THREE.Color(0xffffff);
    exit.material.emissiveMap = exit.material.map;
    exit.material.emissiveIntensity = 0.9;
    g.add(faceX(exit, 0.04, 0, 2.4));
    place(g, props.door);
  }

  // a fire extinguisher on a bracket, its sign above
  if (props.extinguisher) {
    const g = new THREE.Group();
    const red = new THREE.MeshPhysicalMaterial({ color: 0xc8102e, roughness: 0.3, clearcoat: 0.6 });
    box(g, 0.03, 0.12, 0.2, darkMat, 0.015, 0, 0.75);
    const body = new THREE.Mesh(new THREE.CylinderGeometry(0.075, 0.075, 0.5, 24), red);
    body.rotation.x = Math.PI / 2;
    body.position.set(0.11, 0, 0.6);
    body.castShadow = true;
    g.add(body);
    box(g, 0.06, 0.04, 0.08, darkMat, 0.11, 0, 0.89);
    const sign = label(0.2, 0.2, (c) => {
      c.fillStyle = '#c8102e'; c.fillRect(0, 0, 256, 256);
      // an extinguisher pictogram: body, valve, hose
      c.fillStyle = '#fff';
      c.beginPath(); c.roundRect(96, 78, 64, 150, 22); c.fill();
      c.fillRect(112, 50, 32, 30); c.fillRect(96, 44, 70, 12);
      c.lineWidth = 10; c.strokeStyle = '#fff';
      c.beginPath(); c.moveTo(160, 52); c.quadraticCurveTo(205, 60, 190, 150); c.stroke();
    });
    g.add(faceX(sign, 0.005, 0, 1.25));
    place(g, props.extinguisher);
  }

  // high windows along the back wall: daylight
  {
    const sky = new THREE.MeshBasicMaterial({
      map: surfaceMap(512, (c) => {
        const gr = c.createLinearGradient(0, 0, 0, 512);
        gr.addColorStop(0, '#cfe3f4'); gr.addColorStop(0.7, '#eef4f8'); gr.addColorStop(1, '#dfe5e8');
        c.fillStyle = gr; c.fillRect(0, 0, 512, 512);
        c.fillStyle = 'rgba(120,135,150,0.35)';
        for (let x = 0; x < 512; x += 60) c.fillRect(x, 330 - ((x * 37) % 120), 44, 200);
      }),
    });
    const frameMat = std(0x4a525a, 0.5, 0.5);
    const wy = Dp / 2 - 0.01, h0 = 2.65, h1 = 3.55, span = W - 1.2;
    const glass = new THREE.Mesh(new THREE.PlaneGeometry(span, h1 - h0), sky);
    glass.rotation.x = Math.PI / 2;
    glass.position.set(0, wy, floorZ + (h0 + h1) / 2);
    cellGroup.add(glass);
    const n = Math.max(2, Math.round(span / 1.2));
    for (let i = 0; i <= n; i++) box(cellGroup, 0.06, 0.08, h1 - h0 + 0.06, frameMat, -span / 2 + (span * i) / n, wy - 0.03, floorZ + (h0 + h1) / 2);
    for (const z of [h0, h1]) box(cellGroup, span + 0.06, 0.1, 0.06, frameMat, 0, wy - 0.04, floorZ + z);
  }

  // the ceiling: LED panels in a grid
  {
    const ceil = new THREE.Mesh(new THREE.PlaneGeometry(W, Dp), std(0xe3e6e8, 0.9));
    ceil.rotation.x = Math.PI;
    ceil.position.z = floorZ + 4.2;
    cellGroup.add(ceil);
    const panel = new THREE.MeshBasicMaterial({ color: 0xffffff });
    for (let x = -W / 2 + 1; x < W / 2 - 0.5; x += 1.6)
      for (let y = -Dp / 2 + 1; y < Dp / 2 - 0.5; y += 1.6) {
        const m = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 0.6), panel);
        m.rotation.x = Math.PI;
        m.position.set(x, y, floorZ + 4.19);
        cellGroup.add(m);
      }
  }

  // a second yellow line round the fence: keep out
  {
    const yellow = new THREE.MeshStandardMaterial({ color: 0xe5b622, roughness: 0.6 });
    const o = FENCE_OUT + 0.6;
    const [x0, x1, y0, y1] = [CELL.x0 - o, CELL.x1 + o, CELL.y0 - o, CELL.y1 + o];
    for (const [w, d, x, y] of [[x1 - x0, 0.05, (x0 + x1) / 2, y0], [x1 - x0, 0.05, (x0 + x1) / 2, y1],
      [0.05, y1 - y0, x0, (y0 + y1) / 2], [0.05, y1 - y0, x1, (y0 + y1) / 2]]) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), yellow);
      m.position.set(x, y, floorZ + 0.003);
      m.receiveShadow = true;
      cellGroup.add(m);
    }
  }

  // a stack light on the fence's far corner post: green, the cell running
  {
    const g = new THREE.Group();
    const [x, y] = [CELL.x0 - FENCE_OUT, CELL.y1 + FENCE_OUT];
    cyl(g, 0.012, 0.25, darkMat, 0, 0, FENCE_H + 0.12);
    const lamp = (color, on, z) => {
      const m = cyl(g, 0.035, 0.07, new THREE.MeshStandardMaterial({
        color, emissive: on ? color : 0x000000, emissiveIntensity: on ? 1.6 : 0, roughness: 0.3,
        transparent: !on, opacity: on ? 1 : 0.75,
      }), 0, 0, z);
      return m;
    };
    lamp(0xd1242f, false, FENCE_H + 0.29);
    lamp(0xf2c230, false, FENCE_H + 0.365);
    lamp(0x2ea043, true, FENCE_H + 0.44);
    cyl(g, 0.036, 0.02, darkMat, 0, 0, FENCE_H + 0.485);
    g.position.set(x, y, floorZ);
    cellGroup.add(g);
  }

  // warning signs on the fence's far sides, facing in
  {
    const sign = () => label(0.3, 0.3, (c) => {
      c.fillStyle = '#ffffff'; c.fillRect(0, 0, 256, 256);
      c.fillStyle = '#f2c230'; c.fillRect(0, 0, 256, 120);
      c.fillStyle = '#1b1d20';
      c.beginPath(); c.moveTo(128, 12); c.lineTo(190, 110); c.lineTo(66, 110); c.closePath(); c.lineWidth = 8; c.strokeStyle = '#1b1d20'; c.stroke();
      c.font = 'bold 64px sans-serif'; c.fillText('!', 116, 100);
      c.font = 'bold 34px sans-serif'; c.fillText('CAUTION', 54, 165);
      c.font = '24px sans-serif'; c.fillText('Robot in operation', 26, 205); c.fillText('Keep out', 80, 235);
    });
    const midX = (CELL.x0 + CELL.x1) / 2;
    const back = sign();
    back.rotation.x = Math.PI / 2;
    back.position.set(midX, CELL.y1 + FENCE_OUT - 0.02, floorZ + 1.35);
    cellGroup.add(back);
    const side = faceX(sign(), CELL.x0 - FENCE_OUT + 0.02, (CELL.y0 + CELL.y1) / 2, floorZ + 1.35);
    cellGroup.add(side);
  }

  // the robots' cables, along the floor to the cabinet
  if (props.cabinet) {
    const cableMat = std(0x15171a, 0.55);
    const [cx, cy, cr] = props.cabinet;
    const end = new THREE.Vector3(cx + 0.3 * Math.cos(cr), cy + 0.3 * Math.sin(cr), 0);
    bases.forEach(([bx, by], i) => {
      const z = floorZ + cable + 0.002;
      // from under the robot's base, so no cut end shows
      const pts = [new THREE.Vector3(bx, by - 0.04 * i, z), new THREE.Vector3(bx - 0.1, by - 0.08 - 0.04 * i, z), new THREE.Vector3(bx - 0.45, by - 0.2 - 0.04 * i, z),
        new THREE.Vector3((bx + end.x) / 2, end.y + 0.25 + 0.05 * i, z), new THREE.Vector3(end.x, end.y + 0.05 * i, z)];
      const tube = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 48, cable, 8), cableMat);
      tube.receiveShadow = true;
      cellGroup.add(tube);
    });
  }
  parent.add(cellGroup);
  return cellGroup;
}

// Renders with ground-truth ambient occlusion (GTAOPass): contact shadows
// under feet, in corners and between links. `?ao=0` in the address turns
// it off. Returns { render(), setSize(w, h) }.
export function aoRenderer(renderer, scene, camera) {
  const on = new URLSearchParams(location.search).get('ao') !== '0';
  if (!on) {
    return { render: () => renderer.render(scene, camera), setSize: () => {} };
  }
  const target = new THREE.WebGLRenderTarget(1, 1, { type: THREE.HalfFloatType, samples: 4 });
  const composer = new EffectComposer(renderer, target);
  composer.addPass(new RenderPass(scene, camera));
  const ao = new GTAOPass(scene, camera, 1, 1);
  ao.updateGtaoMaterial({ radius: 0.25, distanceExponent: 1, thickness: 1, scale: 1, samples: 12 });
  ao.updatePdMaterial({ lumaPhi: 10, depthPhi: 2, normalPhi: 3, radius: 4, rings: 2, samples: 12 });
  ao.blendIntensity = 0.85;
  composer.addPass(ao);
  composer.addPass(new OutputPass());
  return {
    render: () => composer.render(),
    setSize: (w, h) => {
      composer.setPixelRatio(renderer.getPixelRatio());
      composer.setSize(w, h);
    },
  };
}
