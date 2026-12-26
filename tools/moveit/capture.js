// Captures the MoveIt comparison from the page, with a stepped frame clock
// (every frame advances the page exactly 1/30 s):
//   why:    a goal put inside the post: what is in the way, named and lit
//   moveit: MoveIt 2's own path for a thin-panel query (thin_query.json),
//           replayed and checked: the hand cuts the 6 mm panel
//   ours:   this crate's path for the same query, planned live in the page
const { chromium } = require('playwright');
const fs = require('fs');
const OUT = __dirname;
const Q = JSON.parse(fs.readFileSync(`${OUT}/thin_query.json`));
const STEP = 1000 / 30;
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
  await p.goto('http://localhost:8765/');
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => window.__ready === true)) break;
    await p.evaluate(() => window.__pump(33)); await p.waitForTimeout(100);
  }
  const pump = (ms) => p.evaluate((m) => window.__pump(m), ms);
  const pumpN = async (n) => { for (let i = 0; i < n; i++) await pump(STEP); };
  const statusNow = () => p.evaluate(() => document.getElementById('status').innerText);
  const info = {};
  // `act` either plays on its own (frames are pumped until it is done) or,
  // with `drives`, steps the frames itself
  async function take(name, act, holdS = 1.2, drives = false) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    const frames = [];
    let t = 0;
    const shot = async () => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, status: await statusNow() });
    };
    const frame = async () => { await pump(STEP); t += STEP / 1000; await shot(); };
    await shot();
    if (drives) {
      info[name] = await act(frame);
    } else {
      let done = false;
      const result = act().then((r) => { done = true; return r; });
      while (!done) await frame();
      info[name] = await result;
    }
    for (let i = 0; i < Math.round(holdS * 30); i++) await frame();
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    console.log(name, frames.length, 'frames', JSON.stringify(info[name]));
  }
  // 1. why: the goal slides into the post
  await p.selectOption('#scene', 'table_post');
  await pumpN(10);
  await p.evaluate(() => window.__view([1.5, -1.1, 1.0], [0.45, 0.0, 0.35]));
  await p.evaluate(() => window.__setGoal(0.46, -0.3, 0.35));
  await pumpN(10);
  await take('why', async (frame) => {
    for (let i = 0; i <= 30; i++) {
      await p.evaluate((y) => window.__setGoal(0.46, y, 0.35), -0.3 + (0.3 * i) / 30);
      await frame();
    }
    await p.click('#plan');
    return p.evaluate(() => document.getElementById('status').innerText);
  }, 2.5, true);
  // 2. MoveIt's path, then ours, on the thin panel
  await p.evaluate((q) => window.__setBoxes(q.boxes), Q);
  await p.evaluate(() => window.__view([1.05, 0.95, 0.8], [0.5, 0.0, 0.38]));
  await pumpN(5);
  await take('moveit', () => p.evaluate((q) => window.__replay(q.moveit_waypoints, "MoveIt 2's path", 0x58a6ff), Q));
  const ours = await p.evaluate((q) => {
    const t = performance.now();
    const r = window.__call({ cmd: 'bench_plan', start: q.start, goal: q.goal, boxes: q.boxes, seed: 1 });
    return { ...r, ms: performance.now() - t };
  }, Q);
  await take('ours', () => p.evaluate((w) => window.__replay(w, 'robot_manipulation', 0x3fb950), ours.waypoints));
  info.ours.proposer = ours.proposer;
  fs.writeFileSync(`${OUT}/info.json`, JSON.stringify(info, null, 1));
  console.log('ERRORS', errs.join(' | '));
  await b.close();
})();
