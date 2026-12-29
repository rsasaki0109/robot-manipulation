// Captures the montage's new footage from the page, with a stepped frame
// clock (every frame advances the page exactly 1/30 s, as in tools/moveit):
//   cubbies: three reaches cell to cell in the cubbies scene, out, across
//            and in, the camera drifting slowly round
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
  const busy = () => p.evaluate(() => document.getElementById('plan').disabled);

  const dir = `${OUT}/cubbies`;
  fs.rmSync(dir, { recursive: true, force: true });
  fs.mkdirSync(dir, { recursive: true });
  await p.selectOption('#scene', 'cubbies');
  await pumpN(10);
  const frames = [];
  let t = 0;
  // the camera drifts round behind the arm, keeping the openings in view
  const view = (s) => {
    const a = -2.25 - 1.0 * s;
    const pos = [0.62 + 1.55 * Math.cos(a), 1.55 * Math.sin(a), 1.0 + 0.1 * Math.sin(3 * s)];
    return p.evaluate(([q, g]) => window.__view(q, g), [pos, [0.62, 0.0, 0.36]]);
  };
  const shot = async () => {
    await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
    frames.push({ t, status: await statusNow() });
  };
  const TOTAL = 3 * 12;
  const frame = async () => { await pump(STEP); t += STEP / 1000; await view(Math.min(1, t / TOTAL)); await shot(); };
  await view(0);
  await shot();
  const reaches = [];
  for (let k = 0; k < 3; k++) {
    if (k > 0) {
      await p.click('#randgoal');
      for (let i = 0; i < 12; i++) await frame();
    }
    await p.click('#plan');
    await frame();
    while (await busy()) await frame();
    reaches.push(await p.evaluate(() => document.getElementById('log').innerText.split('\n').filter(Boolean)[0]));
    for (let i = 0; i < 15; i++) await frame();
  }
  fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
  fs.writeFileSync(`${OUT}/info.json`, JSON.stringify({ cubbies: reaches }, null, 1));
  console.log('cubbies', frames.length, 'frames', JSON.stringify(reaches));
  console.log('ERRORS', errs.join(' | '));
  await b.close();
})();
