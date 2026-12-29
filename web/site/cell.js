// The robot cell both pages stand their robots in: a lab floor, the cell's
// mat and safety tape, a fence of clear panels, panelled walls with a band of
// light, and parts racks beyond the fence. Sizes are in metres.
import * as THREE from 'three';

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
// for each rack, against the walls. Returns the group, added to `parent`.
export function robotCell(parent, { floorZ, cell, room, racks }) {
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
    new THREE.MeshStandardMaterial({ color: 0x6f7880, map: epoxy, roughness: 0.42 }));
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
  const skirting = new THREE.Mesh(new THREE.BoxGeometry(W - 0.02, Dp - 0.02, 0.14),
    new THREE.MeshStandardMaterial({ color: 0x3b434b, side: THREE.BackSide }));
  skirting.position.z = floorZ + 0.06;
  cellGroup.add(skirting);
  // a band of light along the walls, and a darker dado below it
  const ledMatWall = new THREE.MeshBasicMaterial({ color: 0xf4f8ff });
  const dado = new THREE.Mesh(new THREE.BoxGeometry(W - 0.03, Dp - 0.03, 1.0),
    new THREE.MeshStandardMaterial({ color: 0x8a96a1, roughness: 0.7, side: THREE.BackSide }));
  dado.position.z = floorZ + 0.5;
  cellGroup.add(dado);
  const strip = new THREE.Mesh(new THREE.BoxGeometry(W - 0.04, Dp - 0.04, 0.05), new THREE.MeshBasicMaterial({ color: 0xf4f8ff, side: THREE.BackSide }));
  strip.position.z = floorZ + 2.35;
  cellGroup.add(strip);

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
  parent.add(cellGroup);
  return cellGroup;
}
