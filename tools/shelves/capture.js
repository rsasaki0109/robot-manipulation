// Captures the shelves comparison from the "Your robot" page
// (web/site/urdf.html) with a stepped frame clock (every frame advances the
// page exactly 1/30 s):
//   moveit: MoveIt 2's own path for one SO-101 shelf query, replayed in the
//           page and checked there every frame
//   ours:   this crate's path for the same query, planned live in the page
// Both play at one pace: the joint that moves most turns 1 rad/s.
//   SO101_DIR=... node capture.js            (reads query.json)
//   STILLS=1 ... node capture.js QUERIES RUN1 RUN2 RUN:INDEX...
//     (no video: a still of each candidate's deepest frame into stills/)
const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');
const OUT = __dirname;
const STEP = 1000 / 30;
const SO101 = process.env.SO101_DIR;
if (!SO101) throw new Error('set SO101_DIR');
const INIT = () => {
  const real = performance.now.bind(performance);
  let virt = real(), at = real(), queue = [], id = 0;
  performance.now = () => virt + (real() - at);
  window.requestAnimationFrame = (cb) => { queue.push([++id, cb]); return id; };
  window.cancelAnimationFrame = (k) => { queue = queue.filter(([i]) => i !== k); };
  window.__pump = (ms) => {
    virt += ms; at = real();
    const q = queue; queue = [];
    for (const [, cb] of q) cb(virt);
  };
};
(async () => {
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: 1280, height: 720 }, deviceScaleFactor: 1 });
  const errs = [];
  p.on('pageerror', (e) => errs.push(e.message));
  p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
  await p.addInitScript(INIT);
  await p.goto('http://localhost:8765/urdf.html');
  const pump = (ms) => p.evaluate((m) => window.__pump(m), ms);
  const pumpN = async (n) => { for (let i = 0; i < n; i++) await pump(STEP); };
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => typeof window.__idle === 'function'
      && !document.getElementById('controls').hidden)) break;
    await pump(33); await p.waitForTimeout(100);
  }
  await p.setInputFiles('#fileinput', [path.join(SO101, 'so101.urdf'),
    ...fs.readdirSync(path.join(SO101, 'meshes')).map((f) => path.join(SO101, 'meshes', f))]);
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => document.getElementById('log').textContent.includes('so101.urdf:'))) break;
    await pump(STEP); await p.waitForTimeout(50);
  }
  // the panel out of the way: the scene fills the frame
  await p.addStyleTag({ content: '#panel { display: none !important; }' });
  await p.evaluate(() => window.dispatchEvent(new Event('resize')));
  await pumpN(3);

  const setup = async (Q) => {
    const r = Q.reach_m;
    await p.evaluate((q) => { window.__setBoxes(q.boxes); window.__setArm(q.start, q.goal); }, Q);
    await p.evaluate((v) => window.__view(...v), [[0.68 * r, -1.35 * r, 0.9 * r], [0.3 * r, 0.0 * r, 0.4 * r]]);
    await pumpN(4);
  };

  if (process.env.STILLS) {
    const [qf, r1, r2, ...picks] = process.argv.slice(2);
    const qs = JSON.parse(fs.readFileSync(qf));
    const runs = [r1, r2].map((f) => JSON.parse(fs.readFileSync(f)).results);
    fs.mkdirSync(`${OUT}/stills`, { recursive: true });
    for (const pick of picks) {
      const [run, index] = pick.split(':').map(Number);
      const Q = { reach_m: qs.reach_m, boxes: qs.scenes.find((s) => s.name === 'shelves').boxes,
        ...qs.queries[index], moveit_waypoints: runs[run - 1].find((x) => x.index === index).waypoints };
      await setup(Q);
      const done = p.evaluate((q) => window.__replay(q.moveit_waypoints, "MoveIt 2's path"), Q);
      let best = -1, i = 0, n = 0;
      for (;;) {
        await pump(STEP); i++;
        const bad = await p.evaluate(() => document.getElementById('status').className === 'bad');
        if (bad && best < 0) best = i;
        if (bad && ++n === 5) await p.screenshot({ path: `${OUT}/stills/${run}_${index}.jpg`, type: 'jpeg', quality: 85 });
        if (await p.evaluate(() => window.__idle())) break;
      }
      await done;
      console.log(pick, 'first hit at frame', best);
    }
    await b.close();
    return;
  }

  const Q = JSON.parse(fs.readFileSync(`${OUT}/query.json`));
  await setup(Q);
  const info = {};
  async function take(name, act, holdS = 1.2) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    const frames = [];
    let t = 0;
    const shot = async () => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, status: await p.evaluate(() => document.getElementById('status').innerText) });
    };
    const frame = async () => { await pump(STEP); t += STEP / 1000; await shot(); };
    await shot();
    let done = false;
    const result = act().then((r) => { done = true; return r; });
    while (!done) await frame();
    info[name] = await result;
    for (let i = 0; i < Math.round(holdS * 30); i++) await frame();
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    console.log(name, frames.length, 'frames', JSON.stringify(info[name]));
  }
  await take('moveit', () => p.evaluate((q) => window.__replay(q.moveit_waypoints, "MoveIt 2's path"), Q));
  await p.evaluate((q) => window.__setArm(q.start, q.goal), Q);
  await pumpN(2);
  const ours = await p.evaluate((q) => {
    const t = performance.now();
    const r = window.__call({ cmd: 'urdf_plan', start: q.start, goal: q.goal, boxes: q.boxes, seed: 1 });
    return { q: r.q, proposer: r.info.proposer, ms: performance.now() - t };
  }, Q);
  await take('ours', () => p.evaluate((w) => window.__replay(w, 'robot_manipulation', 0x3fb950), ours.q));
  info.ours.proposer = ours.proposer;
  info.ours.ms = ours.ms;
  fs.writeFileSync(`${OUT}/info.json`, JSON.stringify(info, null, 1));
  console.log('errors:', errs);
  await b.close();
})();
