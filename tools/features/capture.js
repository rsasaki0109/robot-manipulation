// Captures the montage scenes with a stepped frame clock: every frame the page's
// animation advances exactly STEP ms of page time, however slowly it renders.
// Synchronous planning is still timed in real time (performance.now runs on between
// pumps), and while the workers plan, page time follows real time.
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
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: 1280, height: 720 }, deviceScaleFactor: 1 });
  const errs = [];
  p.on('pageerror', (e) => errs.push(e.message));
  p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
  await p.addInitScript(INIT);
  await p.goto('http://localhost:8765/');
  // keep the page alive while it loads
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => window.__ready === true)) break;
    await p.evaluate(() => window.__pump(33)); await p.waitForTimeout(100);
  }
  const pump = (ms) => p.evaluate((m) => window.__pump(m), ms);
  const busy = () => p.evaluate(() => document.querySelector('#tabs button').disabled);
  const statusNow = () => p.evaluate(() => document.getElementById('status').innerText);
  const waiting = (s) => /^(looking ahead|checking|planning)/.test(s);
  async function scene(name, act, { holdS = 2.5, every = 1, stats = false } = {}) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    const frames = [];
    let t = 0;
    const shot = async (status) => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, status });
    };
    const frame = async () => {
      let s = await statusNow();
      if (waiting(s)) {
        // page time follows real time while it waits on the workers
        const r0 = Date.now();
        while (Date.now() - r0 < 1000) { await pump(STEP); await p.waitForTimeout(STEP); }
        t += (Date.now() - r0) / 1000;
      } else {
        for (let i = 0; i < every; i++) await pump(STEP);
        t += every * STEP / 1000;
      }
      await shot(await statusNow());
    };
    await pump(STEP); await shot(await statusNow());
    await act();
    for (let i = 0; i < 5; i++) await frame();
    while (await busy()) await frame();
    if (stats) await p.evaluate(() => document.getElementById('stats')?.scrollIntoView({ block: 'end' }));
    const n = Math.round(holdS * 30 / every);
    for (let i = 0; i < n; i++) await frame();
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    console.log(name, frames.length, 'frames', t.toFixed(1), 's', JSON.stringify(frames.at(-1).status));
  }
  const tab = async (m) => { await p.click(`#tabs button[data-mode=${m}]`); for (let i = 0; i < 20; i++) await pump(STEP); };
  const want = (n) => !only.length || only.includes(n);

  if (want('plan')) {
    await tab('plan');
    await p.selectOption('#scene', { index: 1 }).catch(() => {});
    for (let i = 0; i < 10; i++) await pump(STEP);
    await scene('plan', async () => { await p.click('#randgoal'); await pump(STEP); await p.click('#plan'); });
  }
  if (want('pick')) { await tab('pick'); await scene('pick', () => p.click('#pick')); }
  if (want('active')) { await tab('active'); await scene('active', () => p.click('#arun')); }
  if (want('crumple') || want('two')) {
    await tab('cloth');
    await scene('crumple', () => p.click('#ccrumple'), { holdS: 1 });
    if (want('two')) await scene('two', () => p.click('#ctwo'), { holdS: 3, every: 4, stats: true });
  }
  console.log('ERRORS', errs.join(' | '));
  await b.close();
})();
