// Captures the Two arms tab with a stepped frame clock (as tools/features):
// every frame the page advances exactly STEP ms of page time.
//   plan:     both arms to random goals the arms would touch reaching
//             straight (a seed found first), planned together
//   handover: arm 1 hands a bar to arm 2
//   carry:    both arms carry a box together
// Writes <scene>/f_*.jpg, <scene>/frames.json and info.json (the page's log).
const { chromium } = require('playwright');
const fs = require('fs');
const OUT = __dirname;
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
  const only = process.argv.slice(2);
  const want = (n) => !only.length || only.includes(n);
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
  const busy = () => p.evaluate(() => document.querySelector('#tabs button').disabled);
  const statusNow = () => p.evaluate(() => document.getElementById('status').innerText);
  const info = fs.existsSync(`${OUT}/info.json`) ? JSON.parse(fs.readFileSync(`${OUT}/info.json`)) : {};
  async function scene(name, act, { holdS = 1.5, every = 1, view = null } = {}) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    if (view) await p.evaluate((v) => window.__view(...v), view);
    const frames = [];
    let t = 0;
    const shot = async () => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, status: await statusNow() });
    };
    const frame = async () => {
      for (let i = 0; i < every; i++) await pump(STEP);
      t += every * STEP / 1000;
      await shot();
    };
    for (let i = 0; i < 3; i++) await pump(STEP);
    await shot();
    await act();
    for (let i = 0; i < 3; i++) await frame();
    while (await busy()) await frame();
    for (let i = 0; i < Math.round(holdS * 30 / every); i++) await frame();
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    info[name] = await p.evaluate(() => document.getElementById('log').innerText.split('\n')[0]);
    console.log(name, frames.length, 'frames', JSON.stringify(info[name]));
  }
  await p.click('#tabs button[data-mode=dual]');
  for (let i = 0; i < 20; i++) await pump(STEP);
  const VIEW = [[0.55, -1.75, 1.15], [0.53, 0, 0.2]];
  if (want('plan')) {
    // a seed whose goals the arms would touch reaching straight
    const goal = await p.evaluate(() => {
      const home = [[0, -0.785, 0, -2.356, 0, 1.571, 0.785], [0, -0.785, 0, -2.356, 0, 1.571, 0.785]];
      for (let s = 1; s < 400; s++) {
        const g = window.__call({ cmd: 'dual_random', q: home, boxes: [], seed: s });
        const r = window.__call({ cmd: 'dual_plan', q: home, goal: g.goal, boxes: [], seed: s });
        if (r.info.straight_touches && r.info.proposer === 'rrt_connect' && r.info.duration_s < 6) return g.goal;
      }
      return null;
    });
    if (!goal) throw new Error('no seed found');
    await p.evaluate((g) => window.__dual.showGoal(g), goal);
    await scene('plan', () => p.click('#dplan'), { view: VIEW });
  }
  if (want('handover')) await scene('handover', () => p.click('#dhand'), { every: 2, view: [[0.62, -1.5, 0.95], [0.55, 0, 0.22]] });
  if (want('carry')) await scene('carry', () => p.click('#dcarry'), { every: 2, view: [[0.62, -1.5, 0.95], [0.55, 0, 0.18]] });
  fs.writeFileSync(`${OUT}/info.json`, JSON.stringify(info, null, 1));
  console.log('ERRORS', errs.join(' | '));
  await b.close();
})();
